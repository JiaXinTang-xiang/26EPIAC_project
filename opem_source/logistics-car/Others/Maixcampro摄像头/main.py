"""Competition runtime: USB QR task -> release USB -> MIPI material tracking."""
from maix import app, camera, display, image, time, pinmap
try:
    from maix import nn
except ImportError:
    nn = None
import cv2
import numpy as np
import re
import os
import struct
import gc
import traceback
from enum import IntEnum
from collections import deque
from itertools import combinations
import math
import time as ring3_time


def release_mipi_camera(cam):
    """Release the sensor pipeline before another mode opens the MIPI camera."""
    if cam is None:
        return
    for name in ("close", "deinit", "stop"):
        fn = getattr(cam, name, None)
        if fn is not None:
            try:
                fn()
            except Exception:
                traceback.print_exc()
            break
    gc.collect()

# -----------------------------------------------------------------------------
# Single-file protocol compatibility
# -----------------------------------------------------------------------------
# MaixVision's temporary "Run" uploads only main.py. The normal deployment uses
# comm/, while this fallback keeps exactly the same UART wire format for that mode.
try:
    from comm.data_interface import MaixUart, VisionDataInterface
    from comm.protocol.message_types import VisionMode
except ImportError:
    # MaixVision "run single file" only uploads main.py. Keep a compact protocol
    # implementation here so UART testing also works without the comm directory.
    class VisionMode(IntEnum):
        IDLE=0; QR=1; TRACK=2; RING=3; DIGIT=4; STACK=5

    def _crc16(data):
        crc=0xFFFF
        for value in data:
            crc^=value<<8
            for _ in range(8):
                crc=((crc<<1)^0x1021)&0xFFFF if crc&0x8000 else (crc<<1)&0xFFFF
        return crc

    def _encode(msg_type,seq,payload=b""):
        payload=bytes(payload)
        body=bytes((1,msg_type&0xFF,len(payload),seq&0xFF))+payload
        return b"\xA5\x5A"+body+struct.pack("<H",_crc16(body))

    class _Frame:
        def __init__(self,msg_type,seq,payload):
            self.msg_type=msg_type; self.seq=seq; self.payload=payload

    class _Parser:
        def __init__(self): self.buffer=bytearray()
        def feed(self,data):
            self.buffer.extend(data); frames=[]
            while True:
                pos=self.buffer.find(b"\xA5\x5A")
                if pos<0:
                    self.buffer[:]=self.buffer[-1:] if self.buffer[-1:]==b"\xA5" else b""; break
                if pos: del self.buffer[:pos]
                if len(self.buffer)<6: break
                if self.buffer[2]!=1:
                    del self.buffer[0]; continue
                length=self.buffer[4]; total=8+length
                if len(self.buffer)<total: break
                raw=bytes(self.buffer[:total])
                crc=struct.unpack_from("<H",raw,total-2)[0]
                if crc!=_crc16(raw[2:-2]):
                    del self.buffer[0]; continue
                frames.append(_Frame(raw[3],raw[5],raw[6:-2])); del self.buffer[:total]
            return frames

    class MaixUart:
        def __init__(self,device=None,baudrate=230400):
            self.device=device; self.baudrate=baudrate; self.serial=None
        def open(self):
            from maix import uart
            self.serial=uart.UART(self.device or uart.list_devices()[0],self.baudrate)
        def read_available(self):
            data=self.serial.read(-1,0)
            return bytes(data) if data else b""
        def write(self,data): self.serial.write(bytes(data)); return len(data)
        def close(self): self.serial=None

    class BatchContext:
        """Authoritative pickup queue; canceled sessions remain rejected until reboot."""
        def __init__(self):
            self.session = 0; self.batch = 0; self.colors = (); self.index = 0
            self.state = "NONE"; self.snapshot = None; self.rejected = set()
            self.owns_track = False

        def start(self, payload):
            p = payload
            if (len(p) != 8 or p[0] != 1 or not (p[1] or p[2]) or
                    p[3] not in (1, 2) or p[4] != 3 or
                    any(c < 1 or c > 6 for c in p[5:])):
                return 1
            session = p[1] | p[2] << 8
            if session in self.rejected:
                return 1
            if session == self.session:
                return 0 if self.batch == p[3] and self.colors == tuple(p[5:]) else 1
            if self.state in ("TRACKING", "WAIT_ARM"):
                return 1
            self.session, self.batch, self.colors = session, p[3], tuple(p[5:])
            self.index = 0; self.state = "TRACKING"; self.snapshot = None; self.owns_track = True
            return 0

        def result(self, payload):
            p = payload
            if (len(p) != 5 or p[0] != 1 or p[3] > 2 or p[4] > 1 or
                    (p[1] | p[2] << 8) != self.session or
                    self.session in self.rejected):
                return 1
            if p[3] < self.index and p[4] == 0:
                return 0
            if p[3] != self.index or self.state != "WAIT_ARM":
                return 1
            if p[4]:
                self.fail()
            else:
                self.index += 1; self.snapshot = None
                self.state = "FINISHED" if self.index == 3 else "TRACKING"
            return 0

        def cancel(self):
            self.fail()
            self.owns_track = False

        def fail(self):
            if self.session:
                self.rejected.add(self.session)
                self.state = "FAILED"; self.snapshot = None

        def tag(self):
            return struct.pack("<BHB", 1, self.session, self.index)

        def position(self, payload):
            if self.state not in ("TRACKING", "WAIT_ARM"):
                return None
            if self.state == "WAIT_ARM" and payload[0]:
                payload = struct.pack("<BhhBB", 1, 0, 0, self.snapshot[8], 1)
            return self.tag() + payload

        def ready(self, payload):
            if self.state == "TRACKING":
                if not payload[0] or payload[1] != self.colors[self.index] or not payload[9] & 1:
                    return None
                self.snapshot = bytes(payload); self.state = "WAIT_ARM"
            if self.state != "WAIT_ARM":
                return None
            return self.tag() + self.snapshot

    class VisionDataInterface:
        def __init__(self,uart):
            self.uart=uart; self.parser=_Parser(); self.seq=0
            self.mode=VisionMode.IDLE; self.target_color=0; self.target_ring=1
            self.target_color_events=[]; self.target_color_generation=0
            self.distance_requested=False
            self.batch_context=BatchContext()
            self._last_heartbeat=0; self._pending_qr=None; self._qr_sent_ms=0; self._qr_retries=0
        def open(self): self.uart.open()
        def close(self): self.uart.close()
        def _send(self,msg_type,payload=b""):
            seq=self.seq; self.seq=(self.seq+1)&0xFF
            self.uart.write(_encode(msg_type,seq,payload)); return seq
        def send_ack(self,msg_type,seq,status=0):
            return self._send(0x02,bytes((msg_type&0xFF,seq&0xFF,status&0xFF)))
        def send_qr_result(self,values):
            payload=bytes(values)
            if len(payload)!=12: raise ValueError("QR_RESULT requires 12 bytes")
            seq=self._send(0x10,payload); self._pending_qr=(seq,payload)
            self._qr_sent_ms=time.ticks_ms(); self._qr_retries=0; return seq
        def send_track_result(self,valid,color,ex,ey,vx,vy,confidence,flags):
            clamp=lambda v:max(-32768,min(32767,int(round(v))))
            payload=struct.pack("<BBhhhhBB",int(bool(valid)),int(color),clamp(ex),clamp(ey),
                                clamp(vx),clamp(vy),max(0,min(100,int(confidence))),int(flags)&255)
            return self._send(0x20,payload)
        def send_distance_result(self,valid,distance_mm=0,confidence=0,flags=0):
            distance=max(0,min(65535,int(round(distance_mm)))) if valid else 0
            return self._send(0x21,struct.pack("<BHBB",int(bool(valid)),distance,
                              max(0,min(100,int(confidence))),int(flags)&255))
        def send_chassis_speed(self,valid,vx=0,vy=0,vw=0,confidence=0,flags=0):
            if not valid: vx=vy=vw=0
            clamp=lambda v:max(-32768,min(32767,int(round(v))))
            return self._send(0x22,struct.pack("<BhhhBB",int(bool(valid)),clamp(vx),clamp(vy),clamp(vw),
                              max(0,min(100,int(confidence))),int(flags)&255))
        def send_chassis_position(self,valid,x_error=0,y_error=0,confidence=0,flags=0):
            if not valid: x_error=y_error=0
            clamp=lambda v:max(-32768,min(32767,int(round(v))))
            payload=struct.pack("<BhhBB",int(bool(valid)),clamp(x_error),
                                clamp(y_error),max(0,min(100,int(confidence))),int(flags)&255)
            if self.batch_context.owns_track:
                payload=self.batch_context.position(payload)
                return self._send(0x26,payload) if payload is not None else None
            return self._send(0x24,payload)
        def send_grab_ready(self,valid,color,distance_mm,ex,ey,confidence,flags=0):
            clamp=lambda v:max(-32768,min(32767,int(round(v))))
            distance=max(0,min(65535,int(round(distance_mm)))) if valid else 0
            payload=struct.pack("<BBHhhBB",int(bool(valid)),int(color)&255,distance,
                                clamp(ex),clamp(ey),max(0,min(100,int(confidence))),int(flags)&255)
            if self.batch_context.owns_track:
                payload=self.batch_context.ready(payload)
                return self._send(0x25,payload) if payload is not None else None
            return self._send(0x23,payload)
        def send_ring_result(self,valid,centers_px,confidence,stability_px):
            flat=[]
            for center in centers_px: flat.extend((int(round(center[0])),int(round(center[1]))))
            while len(flat)<6: flat.extend((0,0))
            payload=struct.pack("<BhhhhhhBH",int(bool(valid)),*flat[:6],
                                max(0,min(100,int(confidence))),
                                max(0,min(65535,int(round(stability_px*10.0)))))
            return self._send(0x30,payload)
        def send_digit_result(self,valid,digit,cx,cy,w,h,confidence,flags=0):
            clamp=lambda v:max(-32768,min(32767,int(round(v))))
            payload=struct.pack("<BBhhhhBB",int(bool(valid)),int(digit)&255,clamp(cx),clamp(cy),
                                clamp(w),clamp(h),max(0,min(100,int(confidence))),int(flags)&255)
            return self._send(0x31,payload)
        def send_status(self,payload=b""):
            return self._send(0x40,bytes(payload))
        def send_error(self,code=1):
            return self._send(0x41,bytes((int(code),)))
        def service(self):
            now=time.ticks_ms()
            for frame in self.parser.feed(self.uart.read_available()):
                status=0
                if frame.msg_type==0x02 and len(frame.payload)==3:
                    if self._pending_qr and frame.payload[0]==0x10 and frame.payload[1]==self._pending_qr[0] and frame.payload[2]==0:
                        self._pending_qr=None
                    continue
                if frame.msg_type in (0x86,0x87):
                    ctx=self.batch_context; old_token=(ctx.session,ctx.index)
                    status=ctx.start(frame.payload) if frame.msg_type==0x86 else ctx.result(frame.payload)
                    if status==0 and ctx.state=="TRACKING" and old_token!=(ctx.session,ctx.index):
                        self.mode=VisionMode.TRACK; self.target_color=ctx.colors[ctx.index]
                    self.send_ack(frame.msg_type,frame.seq,status)
                    continue
                if frame.msg_type==0x80 and len(frame.payload)==1 and frame.payload[0]<=5:
                    if frame.payload[0]!=2: self.batch_context.cancel()
                    self.mode=VisionMode(frame.payload[0])
                elif frame.msg_type==0x81 and len(frame.payload)==1 and 1<=frame.payload[0]<=6:
                    self.target_color=frame.payload[0]
                    self.target_color_events.append(int(frame.payload[0]))
                    self.target_color_events=self.target_color_events[-16:]
                    self.target_color_generation+=1
                elif frame.msg_type==0x82 and len(frame.payload)==1 and 1<=frame.payload[0]<=3:
                    self.target_ring=frame.payload[0]
                elif frame.msg_type==0x83 and len(frame.payload)==0:
                    self.batch_context.cancel()
                    self.mode=VisionMode.IDLE; self.target_color=0; self.target_ring=1; self.target_color_events.clear(); self.distance_requested=False
                elif frame.msg_type==0x84:
                    pass
                elif frame.msg_type==0x85 and len(frame.payload)==0:
                    self.distance_requested=True
                else:
                    status=1
                if frame.msg_type in (0x80,0x81,0x82,0x83,0x84,0x85): self.send_ack(frame.msg_type,frame.seq,status)
            if ((now-self._last_heartbeat)&0xFFFFFFFF)>=500:
                self._send(0x01); self._last_heartbeat=now
            if self._pending_qr and ((now-self._qr_sent_ms)&0xFFFFFFFF)>=120:
                if self._qr_retries>=3:
                    self._pending_qr=None; self._send(0x41,b"\x01")
                else:
                    seq,payload=self._pending_qr; self.uart.write(_encode(0x10,seq,payload))
                    self._qr_sent_ms=now; self._qr_retries+=1
        def pop_target_color_event(self):
            if not self.target_color_events: return None
            return self.target_color_events.pop(0)

# -----------------------------------------------------------------------------
# Three measured rings: embedded for MaixVision single-file deployment.
# Ported from verified test/test_ring_three_detect.py.
# Ring1 is the left endpoint, Ring2 is the middle anchor, and Ring3 is right.
# -----------------------------------------------------------------------------
RING3_W, RING3_H, RING3_FPS = 320, 240, 30
RING3_CAPTURE_W, RING3_CAPTURE_H = 640, 360    # 鍏抽敭锛氫繚鎸佷紶鎰熷櫒 16:9锛岄伩鍏?4:3 妯悜瑁佸壀
RING3_DETECT_WIDTH = 320                # 鏁村箙绛夋瘮渚嬬缉灏忥紱鎻愰珮鍒?480 鍙繚鐣欑粏绾夸絾澧炲姞璁＄畻閲?
RING3_RING1_SIDE = "left"               # 鍦嗙幆1鍦ㄥ乏銆佸渾鐜?灞呬腑銆佸渾鐜?鍦ㄥ彸
RING3_USE_CLAHE = False                 # 榛樿鍚屽弬鑰冩祦绋嬶紝鍏夌収涓嶅潎鏃跺彲灏濊瘯 True
RING3_CANNY_LOW, RING3_CANNY_HIGH = 60, 160
RING3_BLUR_SIZE, RING3_BLUR_SIGMA = 3, 0.8     # 浣庡垎杈ㄧ巼鐢?3x3锛屽噺灏戠粏鐜竟缂樿鎶规帀
RING3_MIN_CONTOUR_POINTS = 12
RING3_MIN_MINOR_AXIS_PX = 8.0           # 妞渾鐩村緞锛屼笉鏄崐寰?
RING3_MAX_MAJOR_AXIS_PX = 140.0
RING3_MIN_ELLIPSE_ASPECT = 0.25
RING3_CENTER_CLUSTER_RADIUS_PX = 5.5    # 鍙傝€?22px / 4锛涘お澶т細鍚堝苟閭昏繎鐗╀綋
RING3_DIAMETER_BAND_GAP_PX = 1.25       # 鍙傝€?5px / 4锛涘尯鍒嗕笉鍚岀洿寰勫眰
RING3_MIN_CLUSTER_SUPPORT = 5          # 涓夌幆娴嬮噺鏃朵竴涓幆鑷冲皯鏈夎繖涔堝鏉℃き鍦嗚疆寤?
RING3_MIN_DIAMETER_BANDS = 4            # 涓夌幆娴嬮噺闇€瑕佸鏉″悓蹇冪嚎
RING3_R2_MIN_CLUSTER_SUPPORT = 4        # 鍗曠嫭閫艰繎R2鏃跺厑璁搁儴鍒嗚疆寤?瑁佸垏
RING3_R2_MIN_DIAMETER_BANDS = 3
RING3_R2_MIN_CONFIDENCE = 0.68            # 首次圆环2获取的最低置信度，仍需连续两帧几何一致
RING3_R2_PAIR_CENTER_TOLERANCE_PX = 9.0   # 斜视时内外环拟合中心允许的最大偏差，单位 px
RING3_R2_MIN_EDGE_SUPPORT = 0.14          # 虚线环边缘在斜视曝光下的最低支持率
RING3_R2_PAIR_RATIO_MIN = 0.36            # 几何回退允许的内外环半径比下限
RING3_R2_PAIR_RATIO_MAX = 0.80            # 几何回退允许的内外环半径比上限
RING3_R2_MAX_CENTER_STEP_PX = 24.0
RING3_R2_MAX_INNER_STEP_PX = 10.0
RING3_R2_MAX_OUTER_STEP_PX = 14.0
RING3_R2_FALLBACK_CONFIRM_FRAMES = 2       # 鏁板瓧2鏆傛椂涓嶅彲璇绘椂锛屽嚑浣曞€欓€夐渶杩炵画绋冲畾涓ゅ抚
RING3_R2_MISS_HOLD_FRAMES = 20          # Stop on misses; re-identify digit 2 after this many frames.
RING3_MIN_STATION_SPAN_RATIO = 0.14     # 涓ょ鍦嗗績璺ㄥ害 / 鍏ㄥ抚瀹藉害
RING3_MAX_COLLINEARITY_ERROR_RATIO = 0.07
RING3_SPACING_RATIO_RANGE = (0.85, 1.15)  # R1-R2 闂磋窛 / R2-R3 闂磋窛
RING3_MIN_CONFIDENCE = 0.65             # 5鏉¤疆寤?4灞傜洿寰勬椂浠嶅厑璁告按骞充笁鐜畬鎴愮‘璁?
RING3_MIN_YAW_CONFIDENCE = 0.80         # 浣庤川閲忎笁鐜笉鍏佽鐩茬洰鏃嬭浆
RING3_STABLE_FRAMES = 2                 # 涓や釜瀹為檯妫€娴嬪抚绋冲畾鍚庡啀纭
RING3_MISS_HOLD_FRAMES = 2              # 鐭紡妫€浠呬繚鐣欏巻鍙诧紝褰撳抚涓嶅緱鎺堟潈
RING3_MISS_HOLD_SECONDS = 0.400
RING3_R2_STABLE_FRAMES = 1              # R2棰勯€艰繎涓嶇瓑寰呬笁甯?
RING3_R2_CENTER_CONFIRM_FRAMES = 1      # R2杩涘叆瀵逛腑绐楀彛鍗充氦缁欎笁鐜井璋?
RING3_MAX_CENTER_JITTER_PX = 1.5        # 鎵€鏈変笁鐜?鎵€鏈夌獥鍙ｅ抚鐩稿涓€肩殑鏈€澶ц窛绂?
RING3_ROI_MARGIN_PX = 25
RING3_ROI_FALLBACK_AFTER_FAILURES = 2
RING3_MAX_OBSERVATIONS = 120            # 闄愬埗宓屽叆寮忚仛绫?缁勫悎鐨勫紑閿€
RING3_MAX_CONTOURS = 96                # 蹇欎贡鑳屾櫙涓嬮檺鍒舵嫙鍚堟鏁?
RING3_MAX_RING_CANDIDATES = 12
RING3_SHOW_EDGES = False                # True: 鐢ㄥ叏甯?Canny 浣滆儗鏅紝鍙犲姞缁撴灉
RING3_SHOW_ALL_CANDIDATES = False        # 闇€瑕佽瘖鏂椂鎵撳紑锛屽钩鏃跺噺灏戠粯鍒跺紑閿€
RING3_PRINT_EVERY_N_FRAMES = 30
RING3_FRAME_TIMEOUT_MS = 5000
# 瀵瑰噯鐩爣鍧囦互妫€娴嬪浘鍧愭爣涓哄崟浣嶏紝涓嶅惈搴曢儴 60px 淇℃伅鍖恒€?
# 褰撳墠浠呰瘑鍒?鏄剧ず瀵瑰噯鐘舵€侊紱搴曠洏鑷姩绾犲亸灏嗗湪閲嶆柊鏍囧畾鍚庢帴鍏ャ€?
RING3_ALIGN_TARGET_CENTER = None        # None=妫€娴嬪浘涓績锛涙爣瀹氬悗鍙啓 (x, y)锛屼緥濡?(160, 90)
RING3_ALIGN_TARGET_YAW_DEG = 0.0         # 0=姘村钩锛涘畨瑁呭瓨鍦ㄥ浐瀹氬亸瑙掓椂鍙爣瀹氭鍊?
RING3_ALIGN_YAW_TOLERANCE_DEG = 1.0
RING3_ALIGN_X_TOLERANCE_PX = 2.0
RING3_ALIGN_Y_TOLERANCE_PX = 2.0
RING3_ALIGN_CONFIRM_FRAMES = 2          # 涓や釜瀹為檯绋冲畾妫€娴嬪抚鍚屾椂婊¤冻瑙掑害/浣嶇疆
# Staged R2 approach. Scales start from the old 4:3 calibration, adjusted
# for 320x180 full-field pixels; calibrate on the installed camera.
RING3_MM_PER_PIXEL_X = (150.0 / 83.0) * (4.0 / 3.0)
RING3_MM_PER_PIXEL_Y = (100.0 / 51.0) * (4.0 / 3.0)
RING3_R2_ASSOCIATION_GATE_PX = 38.0
# 棣栨鑾峰彇鍦嗙幆2鏃剁殑鐢婚潰鍏堥獙涓績锛屽崟浣嶄负妫€娴嬪浘鍍忓儚绱狅紱鏁板瓧2涓嶅彲璇绘椂
# 浠嶅彧鍏佽鍦ㄨ涓績闄勮繎瀵绘壘鍊欓€夛紝閬垮厤鎶婂渾鐜?/3閿佹垚鍦嗙幆2銆?
RING3_R2_INITIAL_CENTER_PX = None
RING3_R2_ACQUIRE_CONFIRM_FRAMES = 2       # 缺少完整三环时，数字 2 与同一圆心连续确认的帧数，单位 帧
RING3_R2_DIGIT_INNER_RATIO      = 0.65    # 数字检测使用短半轴的内圈比例，取值 0..1；避免外侧同心线进入数字区域
RING3_CENTER_REACQUIRE_PX = 6.0
RING3_TRANSLATION_KP = 0.8
RING3_MAX_SPEED_MM_S = 55               # 大误差接近限速，单位 mm/s；末段仍沿用微调增益
RING3_COARSE_START_MM = 30.0           # 大于此视觉误差才叠加接近速度，单位 mm
RING3_COARSE_TRANSLATION_KP = 1.5      # 大误差附加速度增益，单位 (mm/s)/mm
RING3_MIN_SPEED_MM_S = 8
RING3_YAW_SIGN = -1.0             # 瀹炴満鑻ヨ秺璋冭秺鏂滐紝灏?-1.0 鏀逛负 +1.0 鍙嶈浆鏃嬭浆鏂瑰悜銆?
RING3_YAW_KP_MRAD_S_PER_DEG = 18.0
RING3_MAX_YAW_MRAD_S = 100
RING3_MIN_YAW_MRAD_S = 15
RING3_POSITION_FLAG_STAGED = 0x02 # Paired 0x22 then 0x24; STM32 also updated.
# =============================================================================


def ring3_prepare_detection_frame(frame):
    """鏁村箙绛夋瘮渚嬬缉灏忥紝涓嶈杈癸紱杩斿洖鐙珛鍍忕礌瀛樺偍锛屼緵閲婃斁鐩告満缂撳啿鍚庝娇鐢ㄣ€?"""
    height, width = frame.shape[:2]
    target_w = min(RING3_DETECT_WIDTH, width)
    target_h = max(1, int(round(height * target_w / float(width))))
    if (target_w, target_h) == (width, height):
        return frame.copy()
    return cv2.resize(frame, (target_w, target_h), interpolation=cv2.INTER_AREA)


def ring3_extract_observations(frame, clahe=None):
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    if clahe is not None:
        gray = clahe.apply(gray)
    blur = cv2.GaussianBlur(gray, (RING3_BLUR_SIZE, RING3_BLUR_SIZE), RING3_BLUR_SIGMA)
    edges = cv2.Canny(blur, RING3_CANNY_LOW, RING3_CANNY_HIGH)
    # SIMPLE 淇濈暀杞粨杞姌鐐癸紝閬垮厤瀵圭洿绾夸笂鐨勫ぇ閲忛噸澶嶇偣鍋氭き鍦嗘嫙鍚堛€?
    contours, _ = cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    observations = []
    for contour in sorted(contours, key=len, reverse=True)[:RING3_MAX_CONTOURS]:
        if len(contour) < max(5, RING3_MIN_CONTOUR_POINTS):
            continue
        _, _, box_w, box_h = cv2.boundingRect(contour)
        if min(box_w, box_h) < 4:
            continue
        try:
            center, axes, angle = cv2.fitEllipse(contour)
        except cv2.error:
            continue
        values = np.asarray((*center, *axes, angle), dtype=np.float64)
        if not np.all(np.isfinite(values)):
            continue
        major, minor = max(axes), min(axes)
        if minor < RING3_MIN_MINOR_AXIS_PX or major > RING3_MAX_MAJOR_AXIS_PX:
            continue
        if minor / major < RING3_MIN_ELLIPSE_ASPECT:
            continue
        observations.append({"center": np.asarray(center, dtype=np.float64),
                             "axes": axes, "angle": float(angle), "major": major})
        if len(observations) >= RING3_MAX_OBSERVATIONS:
            break
    return observations, edges


def ring3_cluster_observations(observations,
                               min_support=RING3_MIN_CLUSTER_SUPPORT,
                               min_bands=RING3_MIN_DIAMETER_BANDS):
    """鍙傝€冨伐绋嬬殑骞舵煡闆嗚仛绫伙紝鍚屼竴鐜殑澶氭潯鍚屽績杞粨鍚堝苟鎴愪竴涓€欓€夈€?"""
    parent = list(range(len(observations)))

    def root(index):
        while parent[index] != index:
            parent[index] = parent[parent[index]]
            index = parent[index]
        return index

    if observations:
        centers = np.asarray([item["center"] for item in observations])
        dx = centers[:, 0, None] - centers[None, :, 0]
        dy = centers[:, 1, None] - centers[None, :, 1]
        nearby = np.tril(dx * dx + dy * dy <= RING3_CENTER_CLUSTER_RADIUS_PX ** 2, -1)
        firsts, seconds = np.nonzero(nearby)
        # 淇濈暀鍙傝€冪畻娉曠殑骞舵煡闆嗗悎骞惰涔夛紝鍙瀹為檯杩戦偦鎵ц Python 寰幆銆?
        for first, second in zip(firsts.tolist(), seconds.tolist()):
            parent[root(second)] = root(first)
    groups = {}
    for index, observation in enumerate(observations):
        groups.setdefault(root(index), []).append(observation)
    candidates = []
    for group in groups.values():
        diameters = sorted(item["major"] for item in group)
        bands = []
        for diameter in diameters:
            if not bands or diameter - bands[-1] > RING3_DIAMETER_BAND_GAP_PX:
                bands.append(diameter)
        if len(group) < min_support or len(bands) < min_bands:
            continue
        center = np.median(np.asarray([item["center"] for item in group]), axis=0)
        effective = float(np.median(diameters[-min(4, len(diameters)):]))
        centered = [item for item in group
                    if math.hypot(float(item["center"][0] - center[0]),
                                  float(item["center"][1] - center[1])) <= max(1.5, effective * .08)]
        outer = max(centered or group, key=lambda item: item["major"])
        candidates.append({"center": center, "axes": outer["axes"],
                           "angle": outer["angle"], "diameter": effective,
                           "support": len(group), "bands": len(bands)})
    return sorted(candidates, key=lambda item: (item["support"], item["bands"]),
                  reverse=True)[:RING3_MAX_RING_CANDIDATES]


def ring3_select_triple(candidates, full_width, r2_anchor=None):
    """涓夌幆璺ㄥ害銆佸叡绾挎€у拰灏哄/闂磋窛鎵撳垎锛涗笁鐜潎瀹炴祴锛屼笉鐢?P2 澶栨帹銆?"""
    best = None
    points = [(float(item["center"][0]), float(item["center"][1])) for item in candidates]
    pair_distances = {}
    for a in range(len(points)):
        for b in range(a):
            pair_distances[a, b] = math.hypot(points[a][0] - points[b][0], points[a][1] - points[b][1])
    for indices in combinations(range(len(candidates)), 3):
        triple = tuple(candidates[i] for i in indices)
        span, first, third = max((pair_distances[indices[a], indices[b]], a, b)
                                for a in range(3) for b in range(a))
        if span < full_width * RING3_MIN_STATION_SPAN_RATIO or span < 1e-6:
            continue
        middle = 3 - first - third
        p0, p1, p2 = (points[indices[i]] for i in (first, middle, third))
        dx, dy = p2[0] - p0[0], p2[1] - p0[1]
        ox, oy = p1[0] - p0[0], p1[1] - p0[1]
        fraction = (ox * dx + oy * dy) / (span * span)
        collinearity = abs(dx * oy - dy * ox) / (span * span)
        if not .2 < fraction < .8 or collinearity > RING3_MAX_COLLINEARITY_ERROR_RATIO:
            continue
        end1, end3 = sorted((triple[first], triple[third]), key=lambda item: item["center"][0],
                            reverse=RING3_RING1_SIDE == "right")
        ordered = (end1, triple[middle], end3)
        spacing12 = math.hypot(float(ordered[1]["center"][0] - end1["center"][0]),
                               float(ordered[1]["center"][1] - end1["center"][1]))
        spacing23 = math.hypot(float(end3["center"][0] - ordered[1]["center"][0]),
                               float(end3["center"][1] - ordered[1]["center"][1]))
        ratio = spacing12 / spacing23
        if not RING3_SPACING_RATIO_RANGE[0] <= ratio <= RING3_SPACING_RATIO_RANGE[1]:
            continue
        if (r2_anchor is not None and
                float(np.linalg.norm(ordered[1]["center"] - np.asarray(r2_anchor))) >
                RING3_R2_ASSOCIATION_GATE_PX):
            continue
        balance = abs(math.log(ratio))
        geometry = math.exp(-10 * collinearity - .5 * balance)
        confidence = (.55 * geometry + .25 * min(1.0, min(i["support"] for i in ordered) / 10.0)
                      + .20 * min(1.0, min(i["bands"] for i in ordered) / 6.0))
        if confidence < RING3_MIN_CONFIDENCE:
            continue
        penalty = 0.0
        for item, spacing in zip(ordered, (spacing12, (spacing12 + spacing23) / 2, spacing23)):
            size = item["diameter"] / spacing
            penalty += max(0.0, .25 - size) + max(0.0, size - 1.10)
        score = (8 * collinearity + .35 * balance + 2 * penalty
                 - .015 * sum(item["support"] for item in ordered))
        if best is None or score < best[0]:
            best = (score, ordered, ratio, confidence, collinearity)
    return best


class ThreeRingDetector:
    def __init__(self):
        self.samples = deque(maxlen=RING3_STABLE_FRAMES)
        self.roi = None
        self.roi_failures = 0
        self.r2_anchor = None
        self.last_measured = None
        self.misses = 0
        self.digit_templates = None  # 缺环首次获取时才加载数字模板；完整三环与已锁定跟踪不增加数字识别开销
        self.clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)) if RING3_USE_CLAHE else None

    def _identify_r2(self, frame, candidates):
        """只给真实候选标注数字；画面中心和同心轮廓本身不能证明它是圆环 2。"""
        if self.digit_templates is None:
            self.digit_templates = create_ring_digit_templates()
        if self.digit_templates is None:
            return
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        for item in candidates:
            cx, cy = item["center"]
            inner = min(item["axes"]) * .5 * RING3_R2_DIGIT_INNER_RATIO
            recognized = recognize_digit_in_ring(gray, cx, cy, inner, self.digit_templates)
            if recognized is not None and recognized[1] >= DIGIT_RING_MIN_SCORE:
                item["digit"] = recognized[0]              # 当前实测圆环内的数字，1/3 不能授权首次 R2 逼近
                item["digit_confidence"] = recognized[1]  # 数字模板得分，沿用已有数字识别阈值

    def _search(self, frame, roi=None):
        x0, y0, x1, y1 = roi if roi is not None else (0, 0, frame.shape[1], frame.shape[0])
        started = ring3_time.perf_counter()
        observations, local_edges = ring3_extract_observations(frame[y0:y1, x0:x1], self.clahe)
        extracted = ring3_time.perf_counter()
        candidates = ring3_cluster_observations(observations)
        clustered = ring3_time.perf_counter()
        for candidate in candidates:
            candidate["center"] += np.asarray((x0, y0))
        edges = None
        if RING3_SHOW_EDGES:
            edges = np.zeros(frame.shape[:2], np.uint8)
            edges[y0:y1, x0:x1] = local_edges
        selection = ring3_select_triple(candidates, frame.shape[1], self.r2_anchor)
        if selection is None:
            # Re-test actual measured relaxed rings with the same geometry,
            # confidence and locked-R2 gates; never extrapolate missing rings.
            relaxed = ring3_cluster_observations(
                observations, RING3_R2_MIN_CLUSTER_SUPPORT,
                RING3_R2_MIN_DIAMETER_BANDS)
            for candidate in relaxed:
                candidate["center"] += np.asarray((x0, y0))
            candidates = relaxed
            selection = ring3_select_triple(candidates, frame.shape[1], self.r2_anchor)
        if selection is None and candidates and self.r2_anchor is None:
            # 首次缺环时用数字确认 R2；不能按画面中点猜测，也不能外推缺失环授权三环完成。
            self._identify_r2(frame, candidates)
        timings = {"extract": (extracted - started) * 1000,
                   "cluster": (clustered - extracted) * 1000,
                   "triple": (ring3_time.perf_counter() - clustered) * 1000}
        return selection, candidates, edges, len(observations), timings

    def detect(self, frame):
        started = ring3_time.perf_counter()
        now = ring3_time.monotonic()
        if self.last_measured is not None and now - self.last_measured > RING3_MISS_HOLD_SECONDS:
            self.samples.clear()
            self.last_measured = None
        selection, candidates, edges, count, timings = self._search(frame, self.roi)
        scope = "ROI" if self.roi is not None else "FULL"
        if self.roi is not None and selection is None:
            self.roi_failures += 1
            if self.roi_failures >= RING3_ROI_FALLBACK_AFTER_FAILURES:
                self.roi = None
                self.roi_failures = 0
                selection, candidates, edges, count, fallback_times = self._search(frame)
                timings = {key: value + fallback_times[key] for key, value in timings.items()}
                scope = "FULL"
        elif selection is not None:
            self.roi_failures = 0
        result = {"detected": False, "stable": False, "centers": (), "ellipses": (),
                  "raw_centers": (), "raw_yaw_deg": 0.0,
                  "confidence": 0.0, "yaw_deg": 0.0, "spacing_ratio": 0.0,
                  "jitter": 0.0, "samples": 0, "scope": scope, "roi": self.roi,
                  "candidates": candidates, "edges": edges, "observations": count,
                  "processing_ms": 0.0, "stage_ms": timings, "reason": "NO VALID TRIPLE",
                  "history_hold": False, "triple_stage": True}
        if selection is None:
            self.misses += 1
            missing_only = count == 0 or len(candidates) < 3
            result["history_hold"] = bool(missing_only and self.last_measured is not None and
                self.misses <= RING3_MISS_HOLD_FRAMES and
                now - self.last_measured <= RING3_MISS_HOLD_SECONDS)
            if not result["history_hold"]:
                self.samples.clear()
                self.last_measured = None
            if count == 0:
                result["reason"] = "NO ELLIPSES"
            elif len(candidates) < 3:
                result["reason"] = "NEED 3 RINGS"
        else:
            _, ordered, ratio, confidence, _ = selection
            raw_centers = np.asarray([item["center"] for item in ordered])
            raw_delta = raw_centers[2] - raw_centers[0]
            raw_yaw = (math.degrees(math.atan2(raw_delta[1], raw_delta[0])) + 90) % 180 - 90
            partial = any(bool(item.get("predicted", False)) for item in ordered)
            result.update(detected=True, centers=tuple(tuple(p) for p in raw_centers),
                          raw_centers=tuple(tuple(p) for p in raw_centers), raw_yaw_deg=raw_yaw,
                          ellipses=ordered, spacing_ratio=ratio, confidence=confidence,
                          triple_stage=not partial, partial_pair=partial)
            if confidence < RING3_MIN_CONFIDENCE or not RING3_SPACING_RATIO_RANGE[0] <= ratio <= RING3_SPACING_RATIO_RANGE[1]:
                self.samples.clear()
                self.last_measured = None
                result["reason"] = "LOW CONF" if confidence < RING3_MIN_CONFIDENCE else "UNBALANCED"
                # Low-quality candidates must not trap subsequent searches in their ROI.
                self.roi = None
            else:
                self.last_measured = now
                self.misses = 0
                margin = RING3_ROI_MARGIN_PX + max(max(i["axes"]) for i in ordered) / 2.0
                self.roi = (max(0, int(math.floor(raw_centers[:, 0].min() - margin))),
                            max(0, int(math.floor(raw_centers[:, 1].min() - margin))),
                            min(frame.shape[1], int(math.ceil(raw_centers[:, 0].max() + margin))),
                            min(frame.shape[0], int(math.ceil(raw_centers[:, 1].max() + margin))))
                self.samples.append(raw_centers.copy())
                stack = np.asarray(self.samples)
                centers = np.median(stack, axis=0)
                jitter = float(np.max(np.linalg.norm(stack - centers, axis=2)))
                stable = len(self.samples) == RING3_STABLE_FRAMES and jitter <= RING3_MAX_CENTER_JITTER_PX
                result.update(centers=tuple(tuple(p) for p in centers), stable=stable,
                              jitter=jitter, samples=len(self.samples))
                result["reason"] = ("STABLE" if stable else "COLLECTING" if len(self.samples) < RING3_STABLE_FRAMES else "JITTER")
            centers = np.asarray(result["centers"])
            delta = centers[2] - centers[0]
            # Direction of the actual line, independent of left/right numbering.
            result["yaw_deg"] = (math.degrees(math.atan2(delta[1], delta[0])) + 90) % 180 - 90
        result["roi"] = self.roi
        result["processing_ms"] = (ring3_time.perf_counter() - started) * 1000.0
        return result


class RingAlignmentTracker:
    """Align the middle ring and three-ring line from the first valid triple.

    Current triple quality enables both translation and yaw; temporal
    stability gates completion. With incomplete rings, digit 2 establishes
    the first anchor before the same physical ring may guide translation.
    """

    def __init__(self, target_center=RING3_ALIGN_TARGET_CENTER, target_yaw_deg=RING3_ALIGN_TARGET_YAW_DEG):
        self.target_center = target_center
        self.target_yaw_deg = float(target_yaw_deg)
        if (not math.isfinite(self.target_yaw_deg) or RING3_ALIGN_CONFIRM_FRAMES < 1 or
                not all(math.isfinite(v) and v >= 0 for v in
                        (RING3_ALIGN_YAW_TOLERANCE_DEG, RING3_ALIGN_X_TOLERANCE_PX, RING3_ALIGN_Y_TOLERANCE_PX))):
            raise ValueError("Check ALIGN target angle, tolerances and confirmation frames")
        self.count = 0
        self.center_count = 0
        self.centered = False
        self.frame_size = None
        self.last_r2 = None
        self.pending_r2 = None        # 首次缺环获取的待确认圆心；不作为运动授权或已锁定锚点
        self.pending_r2_frames = 0    # 同一数字 2 连续出现的实际图像帧数，漏检/跳变时重新累计
        self.pending_r2_tick = None   # 待确认帧的单调时钟，单位 s；长时间无新帧不能复用首次确认
        self.r2_samples = deque(maxlen=RING3_R2_STABLE_FRAMES)
        self.last_confirmed = None

    def update(self, result, frame_shape):
        now = ring3_time.monotonic()
        if self.last_confirmed is not None and now - self.last_confirmed > RING3_MISS_HOLD_SECONDS:
            self.count = 0
            self.last_confirmed = None
        height, width = frame_shape[:2]
        target = ((width / 2.0, height / 2.0) if self.target_center is None
                  else tuple(float(v) for v in self.target_center))
        if (len(target) != 2 or not all(math.isfinite(v) for v in target) or
                not (0 <= target[0] < width and 0 <= target[1] < height)):
            raise ValueError("ALIGN_TARGET_CENTER must be inside the detection image")
        if self.frame_size != (width, height):
            self.count = self.center_count = 0
            self.centered = False
            self.last_r2 = None
            self.pending_r2 = None
            self.pending_r2_frames = 0
            self.pending_r2_tick = None
            self.last_confirmed = None
            self.r2_samples.clear()
            self.frame_size = (width, height)
        alignment = {"target": target, "target_yaw_deg": self.target_yaw_deg,
                     "error_x": None, "error_y": None, "error_yaw_deg": None,
                     "angle_ok": False, "center_ok": False, "valid": False,
                     "yaw_valid": False,
                     "position_valid": False, "position_confidence": 0.0,
                     "r2": None, "r2_candidate": None, "aligned": False,
                     "state": "WAIT_TRIPLE", "count": 0, "required": RING3_ALIGN_CONFIRM_FRAMES}
        centers = np.asarray(result.get("raw_centers", result["centers"]), dtype=np.float64)
        yaw = result.get("raw_yaw_deg", result["yaw_deg"])
        geometry_ok = (result["detected"] and centers.shape == (3, 2) and
                       np.all(np.isfinite(centers)) and math.isfinite(yaw))
        quality_ok = (geometry_ok and math.isfinite(result["confidence"]) and
                      result["confidence"] >= RING3_MIN_CONFIDENCE and
                      RING3_SPACING_RATIO_RANGE[0] <= result["spacing_ratio"] <= RING3_SPACING_RATIO_RANGE[1])
        triple_valid = (quality_ok and result["stable"] and
                        not result.get("partial_pair", False) and
                        not any(item.get("predicted", False) for item in result.get("ellipses", ())))
        alignment["yaw_valid"] = bool(quality_ok and
                                        result["confidence"] >= RING3_MIN_YAW_CONFIDENCE)
        r2 = None
        confidence = 0.0
        if quality_ok:
            r2 = centers[1]
            # Keep every new triple attached to the previously accepted
            # middle ring.  Without this gate, a neighbouring triple could
            # silently replace the target while the chassis is moving.
            if (self.last_r2 is not None and
                    float(np.linalg.norm(r2 - np.asarray(self.last_r2))) >
                    RING3_R2_ASSOCIATION_GATE_PX):
                quality_ok = False
                triple_valid = False
                r2 = None
            if not quality_ok:
                alignment["yaw_valid"] = False
            else:
                confidence = result["confidence"]
                # 使用三圆环中心连线作为对齐基准。上下横线仅保留预览诊断，
                # 不再作为完成条件；斜视、反光和灰白交界可能使横线暂时消失，
                # 但三圆环结果仍然可靠时应允许继续对齐。
                # The three-ring centerline is the sole yaw reference.
                alignment["error_yaw_deg"] = (yaw - self.target_yaw_deg + 90.) % 180. - 90.
                alignment["angle_ok"] = abs(alignment["error_yaw_deg"]) <= RING3_ALIGN_YAW_TOLERANCE_DEG
        elif not geometry_ok:
            reference = np.asarray(self.last_r2 if self.last_r2 is not None else target)
            ranked = []
            for item in result.get("candidates", ()):
                point = np.asarray(item["center"], dtype=np.float64)
                if (point.shape != (2,) or not np.all(np.isfinite(point)) or
                        item["support"] < RING3_R2_MIN_CLUSTER_SUPPORT or
                        item["bands"] < RING3_R2_MIN_DIAMETER_BANDS):
                    continue
                digit = item.get("digit")
                if digit in (1, 3):
                    continue
                if (self.last_r2 is None and digit != 2 and
                        not item.get("legacy_digit2", False)):
                    # 数字未知的单环即使居中，也可能是被裁切画面中的 R1/R3。
                    continue
                distance = float(np.linalg.norm(point - reference))
                if self.last_r2 is not None and distance > RING3_R2_ASSOCIATION_GATE_PX:
                    continue
                ranked.append((distance, item))
            ranked.sort(key=lambda entry: entry[0])
            # Ambiguous initial acquisition must wait instead of picking a neighbour.
            if ranked and (len(ranked) == 1 or ranked[1][0] - ranked[0][0] >= 8.0):
                item = ranked[0][1]
                r2 = np.asarray(item["center"], dtype=np.float64)
                confidence = item.get("confidence", .55 + .25 * min(1., item["support"] / 10.) + .20 * min(1., item["bands"] / 6.))
                alignment["r2_candidate"] = item
        minimum_confidence = (RING3_MIN_CONFIDENCE if quality_ok
                              else RING3_R2_MIN_CONFIDENCE)
        hold_confirmation = bool(result.get("history_hold", False) and not geometry_ok and
            self.last_confirmed is not None and now - self.last_confirmed <= RING3_MISS_HOLD_SECONDS)
        if r2 is None or confidence < minimum_confidence:
            self.pending_r2 = None
            self.pending_r2_frames = 0
            self.pending_r2_tick = None
            if not hold_confirmation:
                self.count = 0
            self.center_count = 0
            self.r2_samples.clear()
            # Losing three-ring geometry is not evidence that the target
            # moved. Keep searching for a fresh triple, but publish invalid
            # motion until a current measurement returns.
            alignment["state"] = "WAIT_TRIPLE"
            alignment["count"] = self.count
            return alignment
        if not quality_ok and self.last_r2 is None:
            if (self.pending_r2 is None or
                    self.pending_r2_tick is None or
                    now - self.pending_r2_tick > RING3_MISS_HOLD_SECONDS or
                    float(np.linalg.norm(r2 - self.pending_r2)) > RING3_R2_MAX_CENTER_STEP_PX):
                self.pending_r2_frames = 0
            self.pending_r2 = r2.copy()
            self.pending_r2_tick = now
            self.pending_r2_frames += 1
            if self.pending_r2_frames < RING3_R2_ACQUIRE_CONFIRM_FRAMES:
                alignment["state"] = "CONFIRM_R2"
                return alignment
        self.pending_r2 = None
        self.pending_r2_frames = 0
        self.pending_r2_tick = None
        self.last_r2 = tuple(r2)
        self.r2_samples.append(r2.copy())
        stack = np.asarray(self.r2_samples)
        jitter = float(np.max(np.linalg.norm(stack - np.median(stack, axis=0), axis=1)))
        position_valid = (len(self.r2_samples) >= RING3_R2_STABLE_FRAMES and
                          jitter <= RING3_MAX_CENTER_JITTER_PX)
        ex, ey = float(r2[0] - target[0]), float(r2[1] - target[1])
        center_ok = abs(ex) <= RING3_ALIGN_X_TOLERANCE_PX and abs(ey) <= RING3_ALIGN_Y_TOLERANCE_PX
        alignment.update(r2=tuple(r2), error_x=ex, error_y=ey, center_ok=center_ok,
                         position_valid=position_valid, position_confidence=confidence,
                         valid=bool(triple_valid))
        if not position_valid:
            self.count = self.center_count = 0
            alignment["state"] = "COLLECT_R2"
            return alignment
        if abs(ex) > RING3_CENTER_REACQUIRE_PX or abs(ey) > RING3_CENTER_REACQUIRE_PX:
            self.centered = False
        self.center_count = min(self.center_count + 1, RING3_R2_CENTER_CONFIRM_FRAMES) if center_ok else 0
        if self.center_count >= RING3_R2_CENTER_CONFIRM_FRAMES:
            self.centered = True
        if not quality_ok:
            if not hold_confirmation or not center_ok:
                self.count = 0
            # 已确认身份的 R2 可在端环缺失时继续逼近；航向和最终完成仍等待实测三环。
            alignment["state"] = ("APPROACH_R2" if not geometry_ok and
                                   not self.centered else "WAIT_TRIPLE")
        elif not alignment["angle_ok"] or not center_ok:
            self.count = 0
            alignment["state"] = "PARALLEL_ALIGN"
        elif not triple_valid:
            self.count = 0
            alignment["state"] = "COLLECT_TRIPLE"
        else:
            self.count = min(self.count + 1, RING3_ALIGN_CONFIRM_FRAMES)
            self.last_confirmed = now
            alignment["aligned"] = self.count >= RING3_ALIGN_CONFIRM_FRAMES
            alignment["state"] = "ALIGNED" if alignment["aligned"] else "HOLD"
        alignment["count"] = self.count
        return alignment




def ring3_motion_command(alignment):
    """Paired position (mm) and bounded chassis speed (mm/s, mrad/s)."""
    command = {"valid": False, "pos_x": 0, "pos_y": 0, "vx": 0, "vy": 0,
               "vw": 0, "confidence": 0, "flags": RING3_POSITION_FLAG_STAGED}
    if not alignment["position_valid"]:
        return command
    ex, ey = alignment["error_x"], alignment["error_y"]
    # Same image-to-position and position-to-chassis mapping as TRACK mode.
    pos_x = 0 if abs(ey) <= RING3_ALIGN_Y_TOLERANCE_PX else -int(round(ey * RING3_MM_PER_PIXEL_Y))
    pos_y = 0 if abs(ex) <= RING3_ALIGN_X_TOLERANCE_PX else -int(round(ex * RING3_MM_PER_PIXEL_X))
    def speed(error):
        if not error:
            return 0
        # 在原微调曲线上连续叠加远端接近量，边界没有速度跳变；身份、
        # 三环、角度和最后确认条件仍由同一 tracker 授权。
        base = abs(error) * RING3_TRANSLATION_KP
        coarse = max(0.0, abs(error) - RING3_COARSE_START_MM)
        desired = base + max(0.0, RING3_COARSE_TRANSLATION_KP - RING3_TRANSLATION_KP) * coarse
        magnitude = min(RING3_MAX_SPEED_MM_S, max(RING3_MIN_SPEED_MM_S, desired))
        return int(round(math.copysign(magnitude, error)))
    vw = 0
    if alignment["state"] == "PARALLEL_ALIGN" and alignment["yaw_valid"] and not alignment["angle_ok"]:
        error = alignment["error_yaw_deg"] * RING3_YAW_SIGN
        magnitude = min(RING3_MAX_YAW_MRAD_S, max(RING3_MIN_YAW_MRAD_S,
                        abs(error) * RING3_YAW_KP_MRAD_S_PER_DEG))
        vw = int(round(math.copysign(magnitude, error)))
    command.update(valid=True, pos_x=pos_x, pos_y=pos_y, vx=speed(pos_y),
                   vy=speed(-pos_x), vw=vw,
                   confidence=max(80, int(round(alignment["position_confidence"] * 100))),
                   flags=RING3_POSITION_FLAG_STAGED | int(alignment["aligned"]))
    return command


def ring3_draw_alignment_reference(view, alignment):
    """参考线及目标十字只画在预览副本，不能参与下一帧检测。"""
    target = tuple(int(round(v)) for v in alignment["target"])
    color = (0, 255, 0) if alignment["aligned"] else (255, 255, 0)
    angle = math.radians(alignment["target_yaw_deg"])
    dx, dy = math.cos(angle), math.sin(angle)
    # 虚线避免完全盖住同位置的实际三环连线；OpenCV 会裁掉越界线段。
    extent = int(math.hypot(*view.shape[:2]))
    for distance in range(-extent, extent, 12):
        start = (int(round(target[0] + distance * dx)), int(round(target[1] + distance * dy)))
        end = (int(round(target[0] + (distance + 6) * dx)),
               int(round(target[1] + (distance + 6) * dy)))
        cv2.line(view, start, end, color, 1)
    tx, ty = alignment["target"]
    cv2.rectangle(view, (int(round(tx - RING3_ALIGN_X_TOLERANCE_PX)), int(round(ty - RING3_ALIGN_Y_TOLERANCE_PX))),
                  (int(round(tx + RING3_ALIGN_X_TOLERANCE_PX)), int(round(ty + RING3_ALIGN_Y_TOLERANCE_PX))), color, 1)
    cv2.drawMarker(view, target, color, cv2.MARKER_CROSS, 14, 1)
    if alignment["error_x"] is not None:
        current = (int(round(tx + alignment["error_x"])), int(round(ty + alignment["error_y"])))
        cv2.line(view, current, target, (0, 220, 255), 1)


def ring3_draw_ellipse(frame, item, color, thickness=1):
    # Maix OpenCV: use the explicit axes overload rather than RotatedRect.
    center = tuple(int(round(v)) for v in item["center"])
    radii = tuple(max(1, int(round(v / 2.0))) for v in item["axes"])
    cv2.ellipse(frame, center, radii, item["angle"], 0, 360, color, thickness)


def ring3_draw_result(frame, result, fps):
    view = cv2.cvtColor(result["edges"], cv2.COLOR_GRAY2BGR) if RING3_SHOW_EDGES else frame.copy()
    # 主循环传入有连续帧历史的结果；单独调用绘图时只作本帧评估。
    alignment = result.get("alignment")
    if alignment is None:
        alignment = RingAlignmentTracker().update(result, frame.shape)
    if RING3_SHOW_ALL_CANDIDATES:
        for candidate in result["candidates"]:
            ring3_draw_ellipse(view, candidate, (120, 120, 120))
    if result["roi"] is not None:
        x0, y0, x1, y1 = result["roi"]
        cv2.rectangle(view, (x0, y0), (x1 - 1, y1 - 1), (120, 100, 0), 1)
    if result["detected"]:
        points = [tuple(int(round(v)) for v in center)
                  for center in result.get("raw_centers", result["centers"])]
        cv2.polylines(view, [np.asarray(points, np.int32)], False, (255, 0, 255), 1)
        for index, (point, ellipse, color) in enumerate(zip(
                points, result["ellipses"], ((0, 180, 255), (0, 255, 0), (255, 160, 0))), 1):
            ring3_draw_ellipse(view, ellipse, color, 2)
            cv2.drawMarker(view, point, color, cv2.MARKER_CROSS, 10, 1)
            cv2.putText(view, "R%d" % index, (point[0] + 5, point[1] - 7),
                        cv2.FONT_HERSHEY_SIMPLEX, .40, color, 1)
    if not result["detected"] and alignment["r2_candidate"] is not None:
        item = alignment["r2_candidate"]
        ring3_draw_ellipse(view, item, (0, 255, 255), 2)
        point = tuple(int(round(v)) for v in item["center"])
        cv2.drawMarker(view, point, (0, 255, 255), cv2.MARKER_CROSS, 10, 1)
        cv2.putText(view, "R2" if alignment["position_valid"] else "R2?",
                    (point[0] + 5, point[1] - 7), cv2.FONT_HERSHEY_SIMPLEX, .40, (0, 255, 255), 1)
    ring3_draw_alignment_reference(view, alignment)
    # 完整图像等比例放入 320x180，上下信息不覆盖传感器画面。
    canvas = np.zeros((RING3_H, RING3_W, 3), np.uint8)
    viewport_h = RING3_H - 60
    scale = min(RING3_W / float(view.shape[1]), viewport_h / float(view.shape[0]))
    vw, vh = int(round(view.shape[1] * scale)), int(round(view.shape[0] * scale))
    if (vw, vh) != (view.shape[1], view.shape[0]):
        view = cv2.resize(view, (vw, vh), interpolation=cv2.INTER_AREA)
    x0, y0 = (RING3_W - vw) // 2, (viewport_h - vh) // 2
    canvas[y0:y0 + vh, x0:x0 + vw] = view
    motion = result.get("motion", {})
    angle_text = "A=---" if alignment["error_yaw_deg"] is None else "A=%+.2fdeg" % alignment["error_yaw_deg"]
    error_text = angle_text + (" X=--- Y=---" if alignment["error_x"] is None else
                             " X=%+.1f Y=%+.1fpx" % (alignment["error_x"], alignment["error_y"]))
    target_text = "TO=%.1f,%.1f" % alignment["target"]
    center_text = ("R2=%.1f,%.1f " % (alignment["target"][0] + alignment["error_x"],
                                     alignment["target"][1] + alignment["error_y"])
                   if alignment["error_x"] is not None else "R2=--- ")
    lines = ("%s %d/%d %s" % (alignment["state"], alignment["count"],
                                  alignment["required"], result["reason"]),
             error_text,
             center_text + target_text,
             "C=%.2f J=%.1f F=%.1f T=%.1fms" %
             (result["confidence"], result["jitter"], fps, result["processing_ms"]),
             "V=%+d,%+d W=%+d C=%d" %
             (motion.get("vx", 0), motion.get("vy", 0), motion.get("vw", 0),
              motion.get("confidence", 0)))
    for index, text in enumerate(lines):
        cv2.putText(canvas, text, (3, viewport_h + 11 + index * 12), cv2.FONT_HERSHEY_SIMPLEX, .32,
                    (0, 255, 0) if alignment["aligned"] else (0, 220, 255), 1)
    return canvas


def ring3_r2_only_result(candidate, frame_shape):
    """Build the detector result used while the legacy R2 anchor is moving."""
    return {"detected": False, "stable": False, "centers": (), "ellipses": (),
            "raw_centers": (), "raw_yaw_deg": 0.0, "confidence": 0.0,
            "yaw_deg": 0.0, "spacing_ratio": 0.0, "jitter": 0.0,
            "samples": 0, "scope": "LEGACY_R2", "roi": None,
            "candidates": [candidate] if candidate is not None else [],
            "edges": None, "observations": 0, "processing_ms": 0.0,
            "stage_ms": {"extract": 0.0, "cluster": 0.0, "triple": 0.0},
            "reason": "APPROACH R2" if candidate is not None
            else "WAIT R2"}



# -----------------------------------------------------------------------------
# Runtime configuration
# -----------------------------------------------------------------------------
W, H, FPS = 320, 240, 60
RING_OCR_MODEL_PATH = "/root/models/pp_ocr.mud"
RING_OCR_DIGITS = ("1", "2", "3")
RING_OCR_TRIGGER = "2"
RING_OCR_ROI_HALF = 60
RING_OCR_HOLD_FRAMES = 3
RING_OCR_MASK_DIGIT = False
# Set by DIGIT mode and consumed by the following RING mode.  The lower
# controller can still switch modes independently; this value only carries the
# visual anchor across the camera-stage boundary.
PLACEMENT_DIGIT_ANCHOR = None
# Position feedback is sent at approximately one frame period. Display
# conversion is more expensive than UART packing, so refresh the preview less
# often to keep the tracking/control loop responsive.
DISPLAY_INTERVAL_FRAMES = 2
TRACK_MAX_DROPPED_FRAMES = 4              # 原料逼近时最多丢弃的旧缓存帧数，优先取最新帧
TRACK_PREVIEW_INTERVAL_FRAMES = 6         # 只降低预览频率，不降低识别/串口反馈频率
TRACK_FRAME_STALE_TIMEOUT_MS = 500        # 连续无新帧超过此值即撤销旧位置指令，单位 ms
MATERIAL_LOCAL_ROI_HALF = 24              # 160x120 粗定位后的局部精拟合半径，单位 px
MATERIAL_LOCAL_ROI_STABLE_HALF = 20       # 目标稳定锁定后的局部精拟合半径，单位 px
MATERIAL_LOCAL_ROI_MOVING_HALF = 30       # 目标运动或短暂丢失时的局部精拟合半径，单位 px
MATERIAL_LOCAL_ROI_MIN_SIZE = 18          # 局部 ROI 最小边长，避免边缘目标被裁掉
MATERIAL_PARTIAL_MIN_AREA = 8              # 160x120 掩膜像素下限，低于此值视为噪声
MATERIAL_PARTIAL_MIN_CORE_RADIUS = 1.5     # 160x120 距离变换核心半径下限，单位 px
IDLE_PREVIEW_INTERVAL_MS = 100
IDLE_CAMERA_RETRY_MS = 1000
IDLE_FRAME_TIMEOUT_MS = 1000
# ============================== 原料区：排除底部车轮视野 ==============================
# 仅 TRACK 使用；320x240 原图的下边界（不包含），裁剪不改变中心坐标和标定比例。
RAW_MATERIAL_ROI_BOTTOM_Y_PX = 180  # 单位 px，取值 2..240；180 屏蔽底部 1/4，192 屏蔽 1/5，240 不屏蔽

MATERIAL_ALIGN_CENTER = (153, 125)   # calibrated while the gripper holds material
PLACEMENT_ALIGN_CENTER = (153, 125)  # same measured Y-offset; placement deadband stays +/-2 px

# UART0: A16 TX / A17 RX, shared protocol is 230400 8N1.
UART_DEVICE = "/dev/ttyS0"
UART_BAUD = 230400

# MaixCAM sends calibrated relative position in millimetres. H723 owns the
# position-step loop, mecanum mixing, motor direction mapping and safety stop.
POSITION_FLAG_ALIGNED = 0x01
# The ring layout calibration in this project is 150 mm ~= 83 px. Keep the
# lateral scale as the initial value; the forward scale is roughly calibrated
# from a measured 100 mm move producing about 51 image pixels.
CAMERA_MM_PER_PIXEL_X = 150.0 / 83.0
CAMERA_MM_PER_PIXEL_Y = 100.0 / 51.0
MATERIAL_DEADBAND_X_PX = 15
MATERIAL_DEADBAND_Y_PX = 15
# ============================== 原料区：允许夹取的中心误差窗口 ==============================
# ex/ey 为物块中心减去 MATERIAL_ALIGN_CENTER，图像 X 向右、Y 向下为正。
# 两批原料共用；上下界均包含，底盘跟随死区沿用上方 MATERIAL_DEADBAND_*。
# 第二次暂存堆叠对齐使用独立的 STACK_* 参数。
GRAB_ALIGN_DEADBAND_X_PX     = 60.0 / CAMERA_MM_PER_PIXEL_X   # 两批原料夹取水平容差，单位 px；按当前标定为 ±60 mm
GRAB_ALIGN_DEADBAND_Y_MIN_PX = -50.0 / CAMERA_MM_PER_PIXEL_Y  # 两批原料夹取垂直下限，单位 px；对应图像 Y 误差 -50 mm
GRAB_ALIGN_DEADBAND_Y_MAX_PX = 65.0 / CAMERA_MM_PER_PIXEL_Y   # 两批原料夹取垂直上限，单位 px；对应图像 Y 误差 +65 mm
# 原料跟随工作窗，单位 mm（相对固定夹取中心），不随目标重新居中。
# 入口宽于夹取窗，出口留回差；底盘实测位移另由 STM32 整批边界约束。
RAW_FOLLOW_ENTER_X_MM = 125.0
RAW_FOLLOW_ENTER_Y_MIN_MM = -150.0
RAW_FOLLOW_ENTER_Y_MAX_MM = 90.0
RAW_FOLLOW_EXIT_X_MM = 145.0
RAW_FOLLOW_EXIT_Y_MIN_MM = -175.0
RAW_FOLLOW_EXIT_Y_MAX_MM = 105.0
RAW_FOLLOW_ATTEMPT_MS = 3500            # 单次追随预算，不是等当前颜色的总超时
RAW_FOLLOW_NO_PROGRESS_MS = 1100        # 持续追随却不收敛时停车
RAW_FOLLOW_PROGRESS_MM = 4.0           # 抵抗中心拟合抖动的累计收敛量
RAW_FOLLOW_REENTRY_MM = 20.0           # 预算停车后，目标明显回到近处可重新跟随
RAW_FOLLOW_MISSING_REARM_MS = 350       # 连续离开画面后允许下一次进入；短遮挡不重置预算
RAW_GRAB_LOOKAHEAD_MS = 250             # 只排除即将离开夹取窗的目标，不要求完全静止
RAW_GRAB_VELOCITY_SPAN_MS = 25          # 很短的采样不用于离窗预测，避免量化噪声
PLACEMENT_DEADBAND_X_PX = 2
PLACEMENT_DEADBAND_Y_PX = 2

POSITION_SEND_INTERVAL_MS = 8             # 位置反馈发送最小间隔，单位 ms；优先保证底盘快速响应
TRACK_WARMUP_FRAMES = 1                    # 物料跟踪启动预热帧数

# Turntable motion/stop hysteresis.
MOTION_START_SCORE = 7.0
MOTION_STOP_SCORE = 2.8
MOTION_RESTART_SCORE = 4.5
TARGET_START_SPEED_PX_S = 14.0
TARGET_STOP_SPEED_PX_S = 5.0
TARGET_RESTART_SPEED_PX_S = 8.0
# 连续同向位移帧数，用于区分转盘运动与轮廓拟合的往返抖动。
TARGET_DIRECTION_CONFIRM_FRAMES = 2
# 轮廓拟合往返抖动的单帧位移上限，单位 px；超过此值仍按真实运动处理。
TARGET_JITTER_MAX_STEP_PX = 12.0
# Static contour jitter window: distinguish repeated glare/occlusion reversals
# from one-way turntable motion while keeping the thresholds in this config block.
TARGET_STATIC_JITTER_HISTORY_FRAMES = 5
TARGET_STATIC_JITTER_MIN_SPREAD_PX = 28.0
TARGET_STATIC_JITTER_SPREAD_PX = 42.0
TARGET_STATIC_JITTER_MAX_NET_DRIFT_PX = 10.0
# 底盘逼近造成的目标径向收敛判定：最小收敛速度及相对当前位移速度比例。
# 仅用于区分底盘受控运动和转盘重启，不改变位置标定或夹取窗口。
APPROACH_RADIAL_MIN_CLOSING_PX_S = 2.0
APPROACH_RADIAL_CLOSING_RATIO = 0.35
MOTION_CONFIRM_FRAMES = 2
STOP_CONFIRM_FRAMES = 1
TARGET_SPEED_MEDIAN_FRAMES = 2
ALIGN_STABLE_FRAMES = 1
GRAB_ALIGN_STABLE_FRAMES = 2              # 抓取窗口内连续确认帧数
MATERIAL_SWITCH_MISS_FRAMES = 5           # 短暂反光/遮挡允许的连续漏检帧数
GRAB_READY_REPEAT_MS = 120
GRAB_READY_REPEAT_COUNT = 3


class RawFollowGuard:
    """固定工作窗 + 单次追随预算；不以转盘静止为启动条件。"""
    def __init__(self):
        self.active = False
        self.blocked = False
        self.exited = False
        self.missing_since = None
        self.started = None
        self.progress_tick = None
        self.best_error = None
        self.block_error = None
        self.reason = "WAIT"
        self.previous = None
        self.grab_frames = 0

    def update(self, now, *, valid, fresh, x_mm, y_mm, grab_window):
        now = int(now) & 0xFFFFFFFF
        if not valid or not fresh:
            # 只有新鲜图像中的持续缺失才证明目标离开；卡帧不能重置预算。
            if not fresh:
                self.missing_since = None
            else:
                if self.missing_since is None:
                    self.missing_since = now
                if ((now-self.missing_since)&0xFFFFFFFF) >= RAW_FOLLOW_MISSING_REARM_MS:
                    self.exited = True
            self.previous = None
            self.grab_frames = 0
            self.reason = "MISSING" if fresh else "STALE"
            return False, False
        self.missing_since = None
        entry = (abs(x_mm) <= RAW_FOLLOW_ENTER_X_MM and
                 RAW_FOLLOW_ENTER_Y_MIN_MM <= y_mm <= RAW_FOLLOW_ENTER_Y_MAX_MM)
        exit_window = (abs(x_mm) <= RAW_FOLLOW_EXIT_X_MM and
                       RAW_FOLLOW_EXIT_Y_MIN_MM <= y_mm <= RAW_FOLLOW_EXIT_Y_MAX_MM)
        error = (x_mm*x_mm + y_mm*y_mm)**0.5
        if not exit_window:
            self.active = False
            self.exited = True
            self.blocked = True
            self.block_error = error
            self.grab_frames = 0
            self.previous = None
            self.reason = "OUTSIDE"
            return False, False
        recovered = (self.block_error is not None and
                     error <= self.block_error-RAW_FOLLOW_REENTRY_MM)
        if entry and (self.exited or (self.blocked and recovered)):
            self.active = self.blocked = self.exited = False
            self.started = self.progress_tick = self.best_error = None
        if not self.active and not self.blocked and entry:
            self.active = True
            self.started = self.progress_tick = now
            self.best_error = error
        if self.active:
            if error <= self.best_error-RAW_FOLLOW_PROGRESS_MM:
                self.best_error = error
                self.progress_tick = now
            timed_out = ((now-self.started)&0xFFFFFFFF) >= RAW_FOLLOW_ATTEMPT_MS
            stalled = ((now-self.progress_tick)&0xFFFFFFFF) >= RAW_FOLLOW_NO_PROGRESS_MS
            if timed_out or stalled:
                self.active = False
                self.blocked = True
                self.block_error = error
                self.reason = "BUDGET" if timed_out else "NO_PROGRESS"
        # 已停住时目标自己回到夹取窗，也可两帧夹取，不必先重新追随。
        grab_ok = bool(grab_window)
        if self.previous is not None and grab_ok:
            tick, previous_x, previous_y = self.previous
            elapsed = (now-tick)&0xFFFFFFFF
            if elapsed >= RAW_GRAB_VELOCITY_SPAN_MS:
                ratio = RAW_GRAB_LOOKAHEAD_MS / float(elapsed)
                predicted_x = x_mm+(x_mm-previous_x)*ratio
                predicted_y = y_mm+(y_mm-previous_y)*ratio
                grab_ok = (abs(predicted_x) <= GRAB_ALIGN_DEADBAND_X_PX*CAMERA_MM_PER_PIXEL_X and
                           GRAB_ALIGN_DEADBAND_Y_MIN_PX*CAMERA_MM_PER_PIXEL_Y <= predicted_y <=
                           GRAB_ALIGN_DEADBAND_Y_MAX_PX*CAMERA_MM_PER_PIXEL_Y)
        if self.previous is None or ((now-self.previous[0])&0xFFFFFFFF) >= RAW_GRAB_VELOCITY_SPAN_MS:
            self.previous = (now, x_mm, y_mm)
        self.grab_frames = self.grab_frames+1 if grab_ok else 0
        ready = self.grab_frames >= GRAB_ALIGN_STABLE_FRAMES
        if self.active:
            self.reason = "GRAB" if ready else "FOLLOW"
        return bool(self.active and not ready), ready


def target_observation_is_usable_for_approach(*, valid, selected_is_target,
                                              partial):
    """Keep a selected partial contour alive for chassis approach and grab.

    A partial contour still carries a usable centre. Treating it as a missing
    target revokes permission after a few frames and leaves the chassis parked
    beside a clearly visible object.
    """
    return bool(valid and selected_is_target and partial)


def batch_drive_allowed(*, selected_is_target, full_valid, approach_allowed,
                        chassis_locked, approach_stationary, frame_fresh,
                        stationary_target_frames, target_speed,
                        target_motion_moving, target_was_missing,
                        grab_align_stable, partial_target_frames,
                        approach_valid=None):
    """Decide whether the current material error may drive the chassis.

    A fresh target centre starts the approach immediately. approach_valid
    deliberately accepts a usable partial contour; turntable motion is kept
    for diagnostics while the grab window supplies the only grab gate.
    """
    if approach_valid is None:
        # Keep the helper backward compatible for host tests and older callers
        # that only supplied the complete-contour flag.
        approach_valid = full_valid
    # 目标只要有新鲜的可用中心就允许跟随；转盘速度只参与诊断，
    # 不再阻塞底盘逼近。抓取仍由独立的窗口和连续帧门槛负责。
    immediate_target = (
        bool(approach_valid))
    return (bool(selected_is_target) and bool(approach_valid) and
            bool(approach_allowed) and not bool(chassis_locked) and
            immediate_target and
            not bool(grab_align_stable) and
            bool(frame_fresh))


def tracking_material_roi_half(*, full_locked, target_speed,
                               target_miss_frames):
    """Choose a tracking ROI radius without hiding a moving target.

    A stable, already locked target can use a smaller ROI to reduce LAB work.
    Motion or a recent miss expands the ROI so the next complete contour can
    be reacquired before the chassis loses its approach permission.
    """
    if int(target_miss_frames) > 0 or float(target_speed) >= TARGET_RESTART_SPEED_PX_S:
        return MATERIAL_LOCAL_ROI_MOVING_HALF
    if bool(full_locked):
        return MATERIAL_LOCAL_ROI_STABLE_HALF
    return MATERIAL_LOCAL_ROI_HALF

# Stacking approach: first-batch material assigned to position 2 is the target.
STACK_STABLE_FRAMES = 3
STACK_MAX_RMS_JITTER_PX = 2.0
STACK_MAX_SINGLE_ERROR_PX = 4.0
STACK_ALIGN_STABLE_FRAMES = 4
STACK_FILTER_ALPHA = 0.72
STACK_FILTER_BETA = 0.15
STACK_OUTLIER_GATE_PX = 24.0
STACK_MISS_HOLD_FRAMES = 3
# STACK 在 160x120 检测图上的 P2 候选门限；P1/P3 与画面中心的间距
# 通常大于此值，避免多同色物块时全画面误选邻环。
STACK_TARGET_CENTER_GATE_PX = 30.0
# 初次获取允许更大的 P2 偏差，单位为 160x120 检测图像素；建立跟踪后恢复窄门限。
STACK_ACQUIRE_CENTER_GATE_PX = 60.0
# LAB 命中不足时补入同色 HSV；黑色还额外补入暗中性色。仅影响 STACK 掩膜，候选仍受 P2 中心门限约束。
STACK_LAB_FALLBACK_MIN_PIXELS = 80     # 同色 HSV 补充触发门槛，单位为 160x120 掩膜像素；低于此数量才补入
STACK_BLACK_L_MAX            = 110    # 黑色补充掩膜的 L 上限，取值 0..255；调大可接纳更亮的黑色表面
STACK_BLACK_CHROMA_TOL       = 18     # 黑色补充掩膜的 a/b 容差，两通道均为 128±此值；调大接纳更多偏色

# Placement-ring mode.
RING_STABLE_FRAMES = 3
RING_MAX_JITTER_PX = 3.0
RING_MAX_SINGLE_FRAME_ERROR_PX = 6.0
RING_DETECT_SCALE = 0.625
RING_CENTER_TOLERANCE = 9.0
RING_PAIR_CENTER_TOLERANCE = 6.0
RING_INNER_OUTER_RATIO_MIN = 0.42
RING_INNER_OUTER_RATIO_MAX = 0.72
RING_RADIUS_MIN_PX = 14
RING_RADIUS_MAX_PX = 125
RING_ROI_HALF_SIZE = 64
RING_MAX_CENTER_STEP_PX = 24.0
RING_MAX_INNER_STEP_PX = 10.0
RING_MAX_OUTER_STEP_PX = 14.0
RING_RADIUS_ALPHA = 0.42
RING_MISS_HOLD_FRAMES = 20
RING_STABLE_MISS_FRAMES = 5
RING_EXPECTED_GATE_PX = 38.0
# Drawing: P1 <-> P3 is 300 mm, therefore adjacent positions are 150 mm.
# Default scale assumes the 580 mm plate spans about 320 px. Calibrate this one
# vector after fixing camera height: P1=P2+vector, P3=P2-vector.
RING_ADJACENT_SPACING_MM = 150.0
RING_STEP_VECTOR_PX = (83.0, 0.0)
RING_DISPLAY_RADIUS_PX = 28

# Printed-digit OCR mode.
DIGIT_STABLE_FRAMES = 3
DIGIT_MIN_CONFIDENCE = 48
DIGIT_RING_MIN_SCORE = 0.34
DIGIT_RING_RECHECK_EVERY = 6
RING_DIGIT_MIN_MARGIN = 0.055
RING_DIGIT_TWO_ASPECT_MIN = 0.46
RING_DIGIT_STABLE_FRAMES = 3
RING_DIGIT_ROTATION_ANGLES = (-20,-15,-10,-5,0,5,10,15,20)
RING_ALIGN_STABLE_FRAMES = 5
RING_TRACK_MISS_DRIVE_FRAMES = 2
RING_ONE_EURO_MIN_CUTOFF = 1.2
RING_ONE_EURO_BETA = 0.035
RING_ONE_EURO_D_CUTOFF = 1.0
RING_LOCK_RAW_FRAMES = 5
RING_LOCK_RAW_RMS_PX = 2.0
RING_LOCK_RAW_MAX_ERROR_PX = 4.0
RING_LOCK_MAX_SPEED_PX_FRAME = 0.8

# GRAB_READY flag bits.  Distance flags remain reserved for wire compatibility;
# the current automatic workflow does not acquire ToF data.
GRAB_FLAG_ALIGNED = 0x01
GRAB_FLAG_TURNTABLE_STOPPED = 0x08

STATE_WAIT_MOTION = "WAIT_MOTION"
STATE_ROTATING = "ROTATING"
STATE_STOP_CANDIDATE = "STOP_CAND"
STATE_STOPPED = "STOPPED"
STATE_GRAB_SENT = "GRAB_SENT"

QR_RE = re.compile(r"^([1-6]{3})\+([1-3]{3})\+([1-6]{3})\+([1-3]{3})$")

# ============================== 六色物块：HSV 粗定位及堆叠补充 ==============================
# 调参准则：Others/文档/摄像头开发与维护准则.txt；正式识别优先调下方 LAB_PROFILES。
# 依据用户 66 条 HSV 日志代表值收紧并留余量；不是逐像素上下限，仍需在原光照下验证。
# 每段格式为 ((H下限, S下限, V下限), (H上限, S上限, V上限))；上下限均包含。
# OpenCV 8 位 HSV：H=0..179，S/V=0..255；同一颜色多段取并集。
# 字段依次为名称、HSV 范围列表、预览 BGR 颜色；最后的 BGR 只控制画框颜色。
PROFILES = {
    1:("RED", [((0,105,55),(12,255,255)),((168,105,55),(179,255,255))], (0,0,255)),
    2:("YELLOW", [((18,90,75),(38,255,255))], (0,255,255)),
    3:("BLUE", [((105,70,20),(142,255,255))], (255,0,0)),
    4:("GREEN", [((38,85,35),(90,255,255))], (0,255,0)),
    5:("BLACK", [((0,0,0),(179,190,72))], (255,255,255)),
    6:("LIGHT_BLUE", [((82,45,45),(108,255,255)),((78,15,125),(118,145,255))],(255,255,0)),
}

# ============================== 六色物块：LAB 主识别阈值 ==============================
# TRACK 原料和 STACK 堆叠共用；center=(L中心,a中心,b中心)，tol=(L容差,a容差,b容差)。
# 实际范围为 center-tol 到 center+tol，逐通道裁剪至 0..255；调大 tol 放宽该通道，调 center 平移范围。
# OpenCV 8 位 LAB 三通道均为 0..255，a/b 含 +128 偏移；不能直接填 L=0..100、a/b 含负数的理论值。
# L 控制明暗覆盖，a 偏大更红/偏小更绿，b 偏大更黄/偏小更蓝；区分相近颜色优先查看 a/b 实测分布。
# 补光后重新标定（color_calibration_lab.json）。范围由标定文件中的 low/high
# 对称化为 center/tol，以适配现有 make_lab_mask() 接口；上下界只相差至多 1。
# 生产检测与 test_color_circle.py 共用这套 160x120 LAB 掩膜/椭圆流程；
# 保持摄像头 4:3 几何，不能直接改成 160x160，否则中心标定和像素比例会失效。
LAB_PROFILES = {
    # 1 红色：L/a/b 中心及允许的正负偏差；红色漏检优先核对 a、b 和受光面亮度。
    1: {"name": "RED",        "center": (98, 176, 152),  "tol": (33, 18, 13),
        "draw": (0, 0, 255)},
    # 2 黄色：a 容差较窄，避免扩大后混入邻近颜色；先测量再移动 center。
    2: {"name": "YELLOW",     "center": (167, 118, 178), "tol": (45, 8, 21),
        "draw": (0, 255, 255)},
    # 3 蓝色：与浅蓝主要靠 a/b 范围区分；亮部遗漏优先核对 L 上限。
    3: {"name": "BLUE",       "center": (65, 153, 81),   "tol": (25, 16, 22),
        "draw": (255, 0, 0)},
    # 4 绿色：L 容差较宽以覆盖明暗面；混色时优先检查 a/b 范围。
    4: {"name": "GREEN",      "center": (125, 90, 159),  "tol": (50, 16, 15),
        "draw": (0, 255, 0)},
    # 5 黑色：a/b 靠近中性 128；STACK 另有上方 STACK_BLACK_* 暗中性色补充条件。
    5: {"name": "BLACK",      "center": (56, 129, 128),  "tol": (29, 4, 5),
        "draw": (255, 255, 255)},
    # 6 浅蓝：a 容差较窄；高光漏检先看 L/色度实测值，避免同时放宽到灰白背景。
    6: {"name": "LIGHT_BLUE", "center": (121, 123, 102), "tol": (41, 6, 12),
        "draw": (255, 255, 0)},
}
COLOR_IDS = tuple(sorted(LAB_PROFILES))


# -----------------------------------------------------------------------------
# USB QR task acquisition
# -----------------------------------------------------------------------------
QR_CAMERA_INDEX = -1       # -1: automatically select the first USB camera
QR_PROFILE_INDEX = 3       # test_qr_usb.py: MJPG-640x480
QR_DETECTOR_INDEX = 0      # 0: Maix NPU, 1: OpenCV CPU
QR_DETECT_EVERY_N = 1      # 正式扫码每帧检测，缩短从出现二维码到发送结果的最短延迟
QR_OPEN_VERIFY_READS = 5
QR_CAMERA_PROFILES = (
    ("DEFAULT", None, 0, 0),
    ("MJPG-1280x720", "MJPG", 1280, 720),
    ("YUYV-640x480", "YUYV", 640, 480),
    ("MJPG-640x480", "MJPG", 640, 480),
    ("YUYV-320x240", "YUYV", 320, 240),
)


def parse_task(text):
    """兼容连续十二位和四组三位文本，统一校验两批颜色与位置。"""
    text = (text or "").strip()
    # 仅规范完整的连续格式；不修补分隔符缺失或位置错误的载荷。
    if len(text) == 12 and "+" not in text:
        text = "+".join(text[index:index + 3] for index in range(0, 12, 3))
    m = QR_RE.fullmatch(text)
    return [[int(c) for c in group] for group in m.groups()] if m else None


def qr_color_for_pick(task, pick_index):
    """Return the colour at *pick_index* in the QR colour sequence."""
    if not task or len(task) < 1 or pick_index not in (0, 1, 2):
        return 0
    try:
        color = int(task[0][pick_index])
        return color if color in PROFILES else 0
    except (TypeError, ValueError):
        return 0


def usb_video_devices():
    """Return ``(index, name, is_usb)`` entries like test_qr_usb.py."""
    try:
        names = os.listdir("/dev")
    except Exception as exc:
        print("USB enumerate /dev failed:", exc)
        return []
    indices = sorted(int(name[5:]) for name in names
                     if name.startswith("video") and name[5:].isdigit())
    result = []
    for index in indices:
        name = usb_video_name(index)
        try:
            sys_device = "/sys/class/video4linux/video%d/device" % index
            lower_name = name.lower()
            is_usb = ("/usb" in os.path.realpath(sys_device).lower() or
                      any(token in lower_name for token in ("usb", "uvc", "mf100", "mf-100")))
        except Exception:
            is_usb = any(token in name.lower() for token in ("usb", "uvc", "mf100", "mf-100"))
        result.append((index, name, is_usb))
    return result


def usb_video_name(index):
    path = "/sys/class/video4linux/video%d/name" % index
    try:
        with open(path, "r") as stream:
            return stream.read().strip()
    except Exception:
        return "unknown"


def configure_usb_capture(cap, fourcc, width, height):
    """Apply one advertised-style mode; return values are diagnostic only."""
    results = []
    if fourcc:
        results.append(cap.set(cv2.CAP_PROP_FOURCC,
                               cv2.VideoWriter_fourcc(*fourcc)))
    if width:
        results.append(cap.set(cv2.CAP_PROP_FRAME_WIDTH, width))
    if height:
        results.append(cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height))
    results.append(cap.set(cv2.CAP_PROP_FPS, FPS))
    try:
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    except Exception:
        pass
    return all(bool(value) for value in results)


def resolve_qr_camera_index():
    devices = usb_video_devices()
    if devices:
        print("== QR camera devices ==")
        for index, name, is_usb in devices:
            print("  %s /dev/video%d (%s)" %
                  ("[USB]" if is_usb else "[   ]", index, name))
    if QR_CAMERA_INDEX >= 0:
        return QR_CAMERA_INDEX
    for index, _, is_usb in devices:
        if is_usb:
            return index
    print("USB camera: no USB/UVC device found")
    return None


def open_usb():
    """Open exactly one configured profile, matching test_qr_usb.py."""
    index = resolve_qr_camera_index()
    if index is None:
        return None, -1, "NONE"
    profile_index = max(0, min(len(QR_CAMERA_PROFILES) - 1, QR_PROFILE_INDEX))
    mode_name, fourcc, width, height = QR_CAMERA_PROFILES[profile_index]
    cap = cv2.VideoCapture(index)
    if not cap.isOpened():
        print("QR camera open failed: /dev/video%d" % index)
        return None, index, mode_name
    if fourcc:
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, FPS)
    try:
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    except Exception:
        pass
    for _ in range(QR_OPEN_VERIFY_READS):
        ok, frame = cap.read()
        if ok and frame is not None and frame.size:
            actual_w = int(round(cap.get(cv2.CAP_PROP_FRAME_WIDTH)))
            actual_h = int(round(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
            print("QR camera opened: /dev/video%d profile=%s actual=%dx%d" %
                  (index, mode_name, actual_w, actual_h))
            return cap, index, mode_name
    cap.release()
    print("QR camera opened but no frames: /dev/video%d profile=%s" %
          (index, mode_name))
    return None, index, mode_name


class MaixQrDetector:
    def __init__(self):
        self.detector = image.QRCodeDetector()

    def detect(self, frame_bgr):
        rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
        codes = self.detector.detect(
            image.cv2image(rgb, bgr=False, copy=False))
        if not codes:
            return "", None
        code = codes[0]
        return code.payload() or "", code.corners()


class OpenCvQrDetector:
    def __init__(self):
        self.detector = cv2.QRCodeDetector()

    def detect(self, frame_bgr):
        text, corners, _ = self.detector.detectAndDecode(frame_bgr)
        corners = corners.reshape(-1, 2) if corners is not None else None
        return text or "", corners


def scan_task(disp, link, allow_idle_preview=False):
    """Preview USB at startup; only a commanded QR scan may return a task."""
    allowed_modes = ((VisionMode.IDLE, VisionMode.QR) if allow_idle_preview
                     else (VisionMode.QR,))
    cap, index, usb_mode = None, -1, "NONE"
    while not app.need_exit() and cap is None:
        link.service()
        if link.mode not in allowed_modes:
            if link.mode == VisionMode.RING:
                return "ring"
            if link.mode == VisionMode.DIGIT:
                return "digit"
            return "mode_changed"
        cap, index, usb_mode = open_usb()
        if cap is None:
            canvas = np.zeros((H, W, 3), np.uint8)
            cv2.putText(canvas, "USB CAMERA NOT FOUND", (18, 92),
                        cv2.FONT_HERSHEY_SIMPLEX, .58, (0, 0, 255), 2)
            cv2.putText(canvas, "VERIFY USB HOST MODE", (44, 122),
                        cv2.FONT_HERSHEY_SIMPLEX, .48, (255, 255, 255), 1)
            cv2.putText(canvas, "Reconnect camera - retrying...", (32, 150),
                        cv2.FONT_HERSHEY_SIMPLEX, .42, (255, 255, 255), 1)
            disp.show(image.cv2image(canvas, bgr=True, copy=False))
            time.sleep_ms(2000)
    if cap is None:
        return None

    detector = None
    result = None
    frames = 0
    loop_start = time.time()
    last_text = ""
    last_corners = None
    previous_mode = None
    show_preview = False
    try:
        detector = (MaixQrDetector() if QR_DETECTOR_INDEX == 0
                    else OpenCvQrDetector())
        detector_name = ("NPU" if QR_DETECTOR_INDEX == 0 else "CV")

        while not app.need_exit() and result is None:
            link.service()
            if link.mode not in allowed_modes:
                if link.mode == VisionMode.RING:
                    result = "ring"
                elif link.mode == VisionMode.DIGIT:
                    result = "digit"
                else:
                    result = "mode_changed"
                break

            capture_mode = link.mode
            # 同一次 scan_task 可能先处于启动 IDLE 预览、随后收到 QR
            # 授权；只有 IDLE 预览允许绘制，正式 QR 扫码始终关闭显示。
            show_preview = allow_idle_preview and capture_mode == VisionMode.IDLE
            if capture_mode != previous_mode:
                # Do not reuse preview evidence after authorization/reset.
                frames = 0
                loop_start = time.time()
                last_text = ""
                last_corners = None
                previous_mode = capture_mode
            ok, frame = cap.read()
            link.service()
            if link.mode != capture_mode:
                # A command received during capture requires a fresh frame.
                continue
            if not ok or frame is None:
                continue
            frames += 1

            # Detect at the configured interval.  Only the startup IDLE
            # preview renders decoded text/corners; formal QR mode stays on
            # the shortest capture/decode/UART path.
            if (QR_DETECT_EVERY_N <= 1 or
                    (frames - 1) % QR_DETECT_EVERY_N == 0):
                text, corners = detector.detect(frame)
                link.service()
                if link.mode != capture_mode:
                    continue
                if text:
                    task = parse_task(text)
                    # 正式扫码只保留合法任务并立即交给协议发送；不在识别
                    # 线程中绘制文本，避免把未校验文本误显示为已识别。
                    if task and show_preview:
                        last_text = text
                    if task and capture_mode == VisionMode.QR:
                        result = task
                last_corners = corners if show_preview else None

            # 启动预览用于调试；正式扫码跳过框线、文字和整帧显示，
            # 让循环只执行取帧、解码和 UART service。
            if show_preview:
                if last_corners is not None:
                    points = np.asarray(last_corners, np.int32).reshape(-1, 2)
                    if len(points) >= 4:
                        cv2.polylines(frame, [points], True, (0, 255, 0), 2)

                elapsed = time.time() - loop_start
                fps = frames / elapsed if elapsed > 0 else 0.0
                cv2.putText(frame, "FPS=%.1f QR USB%d %s" %
                            (fps, index, detector_name),
                            (4, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                            (0, 255, 0), 2)
                if last_text:
                    cv2.putText(frame, last_text, (4, 48),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                                (0, 255, 255), 2)
                cv2.putText(frame, ("USB PREVIEW - WAIT QR COMMAND"
                                   if capture_mode == VisionMode.IDLE else "QR SCANNING"),
                            (4, 72), cv2.FONT_HERSHEY_SIMPLEX, .42, (0, 255, 255), 1)
                disp.show(image.cv2image(frame, bgr=True, copy=False))
    finally:
        cap.release()
        if detector is not None:
            del detector
        # Let the USB device settle before switching to MIPI tracking.
        time.sleep_ms(50)
    return result


# -----------------------------------------------------------------------------
# MIPI material-top detection and fitted bottom contour
# -----------------------------------------------------------------------------
def make_lab_mask(lab, profile):
    """Build the calibrated LAB mask used by test_color_circle.py."""
    center = np.asarray(profile["center"], dtype=np.int16)
    tolerance = np.asarray(profile["tol"], dtype=np.int16)
    low = np.clip(center - tolerance, 0, 255).astype(np.uint8)
    high = np.clip(center + tolerance, 0, 255).astype(np.uint8)
    mask = cv2.inRange(lab, low, high)
    open_k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
    close_k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, open_k)
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, close_k)


def lab_ellipse_edge_support(mask, cx, cy, axis_a, axis_b, angle_deg):
    """Return the fraction of the fitted ellipse supported by the mask."""
    angles = np.linspace(0.0, 2.0 * np.pi, 36, endpoint=False)
    h, w = mask.shape[:2]
    angle = np.deg2rad(angle_deg)
    cos_a, sin_a = np.cos(angle), np.sin(angle)
    hit = 0
    for theta in angles:
        ex = axis_a * np.cos(theta)
        ey = axis_b * np.sin(theta)
        px = cx + ex * cos_a - ey * sin_a
        py = cy + ex * sin_a + ey * cos_a
        found = False
        for delta in (-1, 0, 1):
            x = int(round(px + delta * np.cos(theta)))
            y = int(round(py + delta * np.sin(theta)))
            if 0 <= x < w and 0 <= y < h and mask[y, x] > 0:
                found = True
                break
        hit += int(found)
    return hit / float(len(angles))


def find_single_lab_circle(mask, expected=None, gate_px=None):
    """Port of test_color_circle.py's fitted top-ellipse detector."""
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
    best = None
    best_score = -1.0
    for contour in sorted(contours, key=cv2.contourArea, reverse=True)[:12]:
        area = float(cv2.contourArea(contour))
        if area < 18 or len(contour) < 5:
            continue
        perimeter = float(cv2.arcLength(contour, True))
        if perimeter <= 1e-6:
            continue
        circularity = 4.0 * np.pi * area / (perimeter * perimeter)
        try:
            (cx, cy), (diam_a, diam_b), angle = cv2.fitEllipse(contour)
        except cv2.error:
            continue
        axis_a, axis_b = 0.5 * float(diam_a), 0.5 * float(diam_b)
        if not 6 <= min(axis_a, axis_b) <= 125:
            continue
        ellipse_area = np.pi * axis_a * axis_b
        fill_ratio = area / max(1.0, ellipse_area)
        if circularity < 0.40 or fill_ratio < 0.45:
            continue
        aspect_ratio = min(axis_a, axis_b) / max(axis_a, axis_b)
        if aspect_ratio < 0.25:
            continue
        distance = 0.0
        proximity = 0.0
        if expected is not None:
            distance = float(np.hypot(cx - expected[0], cy - expected[1]))
            # Apply the P2 association gate to each contour before ranking it.
            # A large unrelated contour must not hide a smaller valid target.
            if gate_px is not None and gate_px > 0.0:
                if distance > gate_px:
                    continue
                proximity = max(0.0, 1.0 - distance / gate_px)
            else:
                proximity = 1.0 / (1.0 + distance / 40.0)
        support = lab_ellipse_edge_support(mask, cx, cy, axis_a, axis_b, angle)
        score = (2.0 * circularity + 1.5 * fill_ratio +
                 0.8 * aspect_ratio + 0.7 * support +
                 0.002 * min(area, 300.0) +
                 (0.55 * proximity if expected is not None else 0.0))
        if score > best_score:
            best_score = score
            best = (float(cx), float(cy), axis_a, axis_b, float(angle), area,
                    circularity, fill_ratio, aspect_ratio, support, best_score)
    return best


def best_lab_material(mask, expected=None, gate_px=55.0):
    """Adapt the test detector's ellipse result to the tracking tuple format."""
    circle = find_single_lab_circle(mask, expected, gate_px)
    if circle is None:
        return None
    cx, cy, axis_a, axis_b, angle, area, circularity, fill_ratio, aspect_ratio, support, score = circle
    distance = (float(np.hypot(cx - expected[0], cy - expected[1]))
                if expected is not None else 0.0)
    if (expected is not None and gate_px is not None and gate_px > 0.0 and
            distance > gate_px):
        return None
    if expected is None:
        continuity = 0.0
    elif gate_px is None or gate_px <= 0.0:
        continuity = 1.0 / (1.0 + distance / 40.0)
    else:
        continuity = max(0.0, 1.0 - distance / gate_px)
    fit_quality = max(0.0, min(1.0, 0.55 * circularity +
                               0.25 * fill_ratio + 0.20 * support))
    final_score = max(0.0, min(1.0, 0.24 * circularity +
                               0.22 * fill_ratio + 0.18 * aspect_ratio +
                               0.18 * support + 0.10 * fit_quality +
                               0.08 * continuity))
    bx = max(0, int(round(cx - max(axis_a, axis_b))))
    by = max(0, int(round(cy - max(axis_a, axis_b))))
    bw = max(1, int(round(2.0 * max(axis_a, axis_b))))
    bh = bw
    return (final_score, bx, by, bw, bh, cx, cy, cx, cy,
            2.0 * axis_a, 2.0 * axis_b, angle, fit_quality)


def material_mask(hsv, ranges):
    mask=np.zeros(hsv.shape[:2],np.uint8)
    for low,high in ranges:
        mask |= cv2.inRange(hsv,np.array(low,np.uint8),np.array(high,np.uint8))
    # Preserve a small entering material fragment, then reconnect its lit/shadow sides.
    open_k=cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(3,3))
    close_k=cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(5,5))
    mask=cv2.morphologyEx(mask,cv2.MORPH_OPEN,open_k)
    return cv2.morphologyEx(mask,cv2.MORPH_CLOSE,close_k)


def coarse_material_center(hsv, ranges, expected=None, gate_px=55.0):
    """在 160x120 HSV 图上快速给出物块中心，供 LAB 精拟合裁剪 ROI。"""
    mask = material_mask(hsv, ranges)
    count, labels, stats, centers = cv2.connectedComponentsWithStats(mask, 8)
    candidates = []
    for label in range(1, count):
        x, y, w, h, area = [int(value) for value in stats[label]]
        if area < 8 or w < 3 or h < 3:
            continue
        cx, cy = [float(value) for value in centers[label]]
        if expected is not None:
            distance = float(np.hypot(cx - expected[0], cy - expected[1]))
            if distance > gate_px:
                continue
        else:
            distance = 0.0
        # 面积优先，距离只在已经锁定目标时用于抑制邻近同色物块。
        candidates.append((area - 0.35 * distance, cx, cy))
    if not candidates:
        return None
    _, cx, cy = max(candidates, key=lambda item: item[0])
    return (cx, cy)


def coarse_lab_center(mask, expected=None, gate_px=55.0):
    """Return a fast connected-component center from an already-built LAB mask.

    HSV can miss a specular or desaturated entering object.  The LAB mask is
    still cheap to label; using its component center avoids waiting for the
    full ellipse fit before the chassis receives its first approach command.
    """
    count, labels, stats, centers = cv2.connectedComponentsWithStats(mask, 8)
    candidates = []
    for label in range(1, count):
        x, y, w, h, area = [int(value) for value in stats[label]]
        if area < 8 or w < 3 or h < 3:
            continue
        cx, cy = [float(value) for value in centers[label]]
        distance = 0.0
        if expected is not None:
            distance = float(np.hypot(cx - expected[0], cy - expected[1]))
            if distance > gate_px:
                continue
        candidates.append((area - 0.35 * distance, cx, cy))
    if not candidates:
        return None
    _, cx, cy = max(candidates, key=lambda item: item[0])
    return (cx, cy)


def _offset_material_result(found, x0, y0):
    """把局部 LAB 拟合结果还原为 160x120 全图坐标。"""
    if found is None or (x0 == 0 and y0 == 0):
        return found
    values = list(found)
    for index in (1, 5, 7):
        values[index] += x0
    for index in (2, 6, 8):
        values[index] += y0
    return tuple(values)


def _material_local_roi(image, center, half=None):
    """返回包含候选中心的局部 ROI 及其在原图中的左上角。"""
    if center is None:
        return None, 0, 0
    height, width = image.shape[:2]
    cx, cy = [int(round(value)) for value in center]
    half = MATERIAL_LOCAL_ROI_HALF if half is None else half
    half = max(int(half), MATERIAL_LOCAL_ROI_MIN_SIZE // 2)
    x0 = max(0, min(width - 1, cx - half))
    y0 = max(0, min(height - 1, cy - half))
    x1 = min(width, max(x0 + MATERIAL_LOCAL_ROI_MIN_SIZE, cx + half + 1))
    y1 = min(height, max(y0 + MATERIAL_LOCAL_ROI_MIN_SIZE, cy + half + 1))
    x0 = max(0, x1 - max(MATERIAL_LOCAL_ROI_MIN_SIZE, 2 * half + 1))
    y0 = max(0, y1 - max(MATERIAL_LOCAL_ROI_MIN_SIZE, 2 * half + 1))
    return image[y0:y1, x0:x1], x0, y0


def best_material(mask, expected=None, gate_px=55.0):
    count,labels,stats,_=cv2.connectedComponentsWithStats(mask,8)
    ih,iw=mask.shape; candidates=[]
    for label in range(1,count):
        x,y,w,h,area=map(int,stats[label])
        if not 90 <= area <= 5200 or x<=2 or y<=2 or x+w>=iw-2 or y+h>=ih-2: continue
        aspect=float(w)/max(1,h); fill=float(area)/max(1,w*h)
        if not 0.58<=aspect<=1.72 or not 0.44<=fill<=0.97: continue
        roi=(labels[y:y+h,x:x+w]==label).astype(np.uint8)*255
        # Solid top-circle core: a cable can add area, but cannot create this peak.
        distance_map=cv2.distanceTransform(roi,cv2.DIST_L2,5)
        _,core_radius,_,core_at=cv2.minMaxLoc(distance_map)
        if core_radius<4.0 or core_radius<0.20*min(w,h): continue
        peak_y,peak_x=np.where(distance_map>=0.82*core_radius)
        local_cx=float(np.mean(peak_x)) if peak_x.size else float(core_at[0])
        local_cy=float(np.mean(peak_y)) if peak_y.size else float(core_at[1])
        core_x=float(x)+local_cx; core_y=float(y)+local_cy
        contours,_=cv2.findContours(roi,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
        if not contours: continue
        contour=max(contours,key=cv2.contourArea)
        if len(contour)<5: continue
        contour_area=float(cv2.contourArea(contour)); perimeter=float(cv2.arcLength(contour,True))
        circularity=4.0*np.pi*contour_area/max(1.0,perimeter*perimeter)
        if circularity<0.50: continue
        hull=cv2.contourArea(cv2.convexHull(contour))
        solidity=contour_area/max(1.0,hull)
        if solidity<0.77: continue
        # Fit the actual outer/bottom contour. Perspective may make it elliptical,
        # so validate ellipse axes and point-to-ellipse residual instead of forcing
        # a mathematically perfect circle.
        (ellipse_cx,ellipse_cy),(ellipse_w,ellipse_h),ellipse_angle=cv2.fitEllipse(contour)
        if ellipse_w<8.0 or ellipse_h<8.0: continue
        ellipse_ratio=min(ellipse_w,ellipse_h)/max(ellipse_w,ellipse_h)
        if ellipse_ratio<0.56: continue
        concentric_error=float(np.sqrt((ellipse_cx-local_cx)**2+(ellipse_cy-local_cy)**2))
        if concentric_error>max(4.0,0.24*min(ellipse_w,ellipse_h)): continue
        points=contour.reshape(-1,2).astype(np.float32)
        dx=points[:,0]-ellipse_cx; dy=points[:,1]-ellipse_cy
        angle_rad=float(ellipse_angle*np.pi/180.0)
        ca=float(np.cos(angle_rad)); sa=float(np.sin(angle_rad))
        xr=dx*ca+dy*sa; yr=-dx*sa+dy*ca
        normalized=np.sqrt((xr/max(1.0,ellipse_w/2.0))**2+
                           (yr/max(1.0,ellipse_h/2.0))**2)
        residual=float(np.median(np.abs(normalized-1.0)))
        inlier_ratio=float(np.mean(np.abs(normalized-1.0)<=0.24))
        if residual>0.25 or inlier_ratio<0.60: continue
        fit_quality=max(0.0,min(1.0,(1.0-residual/0.25)*0.55+
                                   inlier_ratio*0.30+ellipse_ratio*0.15))
        cx=core_x; cy=core_y
        continuity=0.0
        if expected is not None:
            distance=float(np.sqrt((cx-expected[0])**2+(cy-expected[1])**2))
            # A one-frame jump larger than 110 full-resolution pixels is not the
            # same physical material. It is usually a cable or background object.
            if distance>gate_px: continue
            continuity=max(0.0,1.0-distance/gate_px)
        score=(.18*fill+.18*solidity+.18*circularity+.10*min(aspect,1/aspect)+
               .10*continuity+.16*fit_quality+.10*ellipse_ratio)
        outer_radius=0.5*max(ellipse_w,ellipse_h)
        global_ellipse_cx=float(x)+ellipse_cx; global_ellipse_cy=float(y)+ellipse_cy
        bx=max(0,int(round(global_ellipse_cx-outer_radius)))
        by=max(0,int(round(global_ellipse_cy-outer_radius)))
        bw=min(iw-bx,int(round(2.0*outer_radius))); bh=min(ih-by,int(round(2.0*outer_radius)))
        candidates.append((score,bx,by,bw,bh,core_x,core_y,
                           global_ellipse_cx,global_ellipse_cy,ellipse_w,ellipse_h,
                           ellipse_angle,fit_quality))
    return max(candidates) if candidates else None


def partial_material(mask, expected=None, gate_px=None):
    """Low-confidence acquisition from a small compact colour patch."""
    count,labels,stats,centers=cv2.connectedComponentsWithStats(mask,8)
    best=None
    for label in range(1,count):
        x,y,w,h,area=map(int,stats[label])
        if area<MATERIAL_PARTIAL_MIN_AREA or area>2600: continue
        aspect=float(w)/max(1,h); fill=float(area)/max(1,w*h)
        if not 0.42<=aspect<=2.35 or fill<0.38: continue
        roi=(labels[y:y+h,x:x+w]==label).astype(np.uint8)*255
        distance_map=cv2.distanceTransform(roi,cv2.DIST_L2,5)
        _,core_radius,_,_=cv2.minMaxLoc(distance_map)
        if core_radius<MATERIAL_PARTIAL_MIN_CORE_RADIUS or core_radius<0.10*min(w,h): continue
        cx,cy=[float(v) for v in centers[label]]
        if expected is not None and gate_px is not None and gate_px > 0.0:
            if float(np.hypot(cx - expected[0], cy - expected[1])) > gate_px:
                continue
        compactness=min(1.0,core_radius/max(1.0,0.25*min(w,h)))
        score=area*(0.55*fill+0.45*compactness)
        candidate=(score,x,y,w,h,cx,cy)
        if best is None or candidate[0]>best[0]: best=candidate
    if best is None: return None
    _,x,y,w,h,cx,cy=best
    diameter=max(4.0,float(max(w,h)))
    return (0.18,x,y,w,h,cx,cy,cx,cy,diameter,diameter,0.0,0.18)


def tracking_color_set(task,target_color,preferred_batch=0):
    """Return the current QR batch's three colours without changing the protocol.

    TARGET_COLOR identifies the requested material.  Keep using the current batch
    while it contains that colour; otherwise move to the other QR batch.  This
    lets TRACK inspect all three turntable colours at once while H723 continues to
    send only the existing one-byte TARGET_COLOR command.
    """
    groups=[]
    if task:
        for index in (0,2):
            if index>=len(task): continue
            colors=[]
            for value in task[index]:
                color_id=int(value)
                if color_id in PROFILES and color_id not in colors: colors.append(color_id)
            if colors: groups.append((index//2,colors))
    if not groups:
        return ([target_color] if target_color in PROFILES else list(PROFILES)),0
    for batch,colors in groups:
        if batch==preferred_batch and target_color in colors: return colors,batch
    for batch,colors in groups:
        if target_color in colors: return colors,batch
    for batch,colors in groups:
        if batch==preferred_batch: return colors,batch
    return groups[0][1],groups[0][0]


def detect_turntable_materials(lab, color_ids, tracked_color=0, expected=None,
                               hsv=None, candidate_center=None,
                               local_roi_half=None):
    """Detect colours with HSV coarse localization and local LAB fitting.

    LAB remains the authority for the fitted center.  HSV only narrows the
    search area; a failed local fit always retries on the complete 160x120
    image so entering, edge-clipped, or temporarily desaturated objects are
    still observable.
    """
    detected={}
    for color_id in color_ids:
        if color_id not in LAB_PROFILES: continue
        mask=None
        local_expected = expected if color_id == tracked_color else None
        found = None
        local_lab = None
        local_mask = None
        local_fit_expected = None
        x0 = y0 = 0
        coarse_available = hsv is None or local_expected is not None
        partial_observation = False
        center = None
        if hsv is not None and color_id in PROFILES:
            center = (candidate_center if color_id == tracked_color
                      and candidate_center is not None else
                      coarse_material_center(hsv, PROFILES[color_id][1],
                                             local_expected))
            if center is None:
                # HSV is intentionally permissive for speed, but it can miss
                # glare and low-saturation material.  Build one LAB mask and
                # use its connected component as a fast acquisition anchor.
                mask = make_lab_mask(lab, LAB_PROFILES[color_id])
                center = coarse_lab_center(mask, local_expected)
            coarse_available = coarse_available or center is not None
            if local_roi_half is None:
                local_lab, x0, y0 = _material_local_roi(lab, center)
            else:
                local_lab, x0, y0 = _material_local_roi(
                    lab, center, local_roi_half)
            if local_lab is not None:
                local_mask = make_lab_mask(local_lab, LAB_PROFILES[color_id])
                local_fit_expected = (
                    (local_expected[0] - x0, local_expected[1] - y0)
                    if local_expected is not None else None)
                found = _offset_material_result(
                    best_lab_material(local_mask, local_fit_expected), x0, y0)
                if found is None:
                    # A compact coarse blob is enough to start the visual
                    # approach.  Do this before the full-frame LAB pass so an
                    # entering object gets a prompt partial box instead of
                    # waiting for the expensive fallback fit.
                    local_partial = partial_material(local_mask)
                    if local_partial is not None:
                        found = _offset_material_result(local_partial, x0, y0)
                        partial_observation = True
        if found is None:
            # Only pay for the full LAB morphology when coarse localization or
            # the local fit failed; this is the normal-path CPU saving.
            if mask is None:
                mask=make_lab_mask(lab, LAB_PROFILES[color_id])
            found=best_lab_material(mask,local_expected)
        legacy_fit = globals().get("best_material")
        if found is None and legacy_fit is not None and coarse_available:
            # The calibrated ellipse fit is the preferred detector, but a
            # partially lit or edge-clipped material can fail that fit while
            # still having a valid compact contour.  Reuse the Old pipeline's
            # complete-contour fit before publishing a low-confidence partial
            # observation; this keeps the chassis approach alive when the
            # object is visibly present.
            legacy_mask = local_mask if local_lab is not None else mask
            legacy_expected = (local_fit_expected if local_lab is not None
                               else local_expected)
            try:
                legacy_found = legacy_fit(legacy_mask, legacy_expected)
                if legacy_found is None and local_lab is not None:
                    # A moving/entering object can be clipped by the local ROI;
                    # retry the same permissive fit on the full-frame mask before
                    # declaring it absent.
                    legacy_found = legacy_fit(mask, local_expected)
                    if legacy_found is not None:
                        found = legacy_found
            except (cv2.error, ValueError, TypeError):
                legacy_found = None
            if local_lab is not None and legacy_found is not None:
                if found is None:
                    found = _offset_material_result(legacy_found, x0, y0)
            elif found is None:
                found = legacy_found
        if partial_observation:
            # Keep the local fast observation.  ``mask`` is intentionally
            # still None here; replacing it with partial_material(mask) would
            # discard a valid entering object and can even pass None into
            # OpenCV, creating the apparent recognition delay.
            partial = True
        elif found is None:
            if mask is None:
                mask = make_lab_mask(lab, LAB_PROFILES[color_id])
            found = partial_material(mask)
            partial = found is not None
        else:
            partial = False
        if found is not None: detected[color_id]=(found,partial)
    return detected


def nearest_turntable_material(detected):
    """Choose the material that reaches the calibrated gripper point first."""
    if not detected: return 0,None,False
    def rank(item):
        color_id,(found,partial)=item
        cx=found[5]*2.0; cy=found[6]*2.0
        distance=np.hypot(cx-MATERIAL_ALIGN_CENTER[0],cy-MATERIAL_ALIGN_CENTER[1])
        # Prefer the next object physically closest to the gripper.  The small
        # penalty prevents a weak edge fragment beating an equally close full top.
        return distance+(18.0 if partial else 0.0),-float(found[0]),color_id
    color_id,(found,partial)=min(detected.items(),key=rank)
    return color_id,found,partial


def image_error_to_chassis_position(ex,ey,deadband_x=MATERIAL_DEADBAND_X_PX,
                                    deadband_y=MATERIAL_DEADBAND_Y_PX):
    """Map image axes to calibrated chassis position errors in millimetres."""
    x_error=0 if abs(ey)<=deadband_y else -int(round(ey*CAMERA_MM_PER_PIXEL_Y))
    y_error=0 if abs(ex)<=deadband_x else -int(round(ex*CAMERA_MM_PER_PIXEL_X))
    return x_error,y_error


def image_error_within_grab_deadband(ex, ey):
    """判断两批原料是否在允许夹取窗口内；ex/ey 单位 px，Y 向下为正。"""
    return (abs(ex) <= GRAB_ALIGN_DEADBAND_X_PX and
            GRAB_ALIGN_DEADBAND_Y_MIN_PX <= ey <= GRAB_ALIGN_DEADBAND_Y_MAX_PX)


# -----------------------------------------------------------------------------
# Placement-zone mode: locate position 2, derive positions 1 and 3 geometrically
# -----------------------------------------------------------------------------
def calculate_ring_centers(center2):
    """Return protocol order [position1, position2, position3] from P2 anchor."""
    cx,cy=center2; dx,dy=RING_STEP_VECTOR_PX
    return [(cx+dx,cy+dy),(cx,cy),(cx-dx,cy-dy)]


class RingCenterOneEuro:
    def __init__(self):
        self.ready=False; self.x=self.y=self.raw_x=self.raw_y=0.0
        self.dx=self.dy=0.0; self.dt=1.0/FPS
    def _alpha(self,cutoff):
        tau=1.0/(2.0*np.pi*max(.01,cutoff))
        return 1.0/(1.0+tau/self.dt)
    def reset(self):
        self.ready=False; self.dx=self.dy=0.0
    def update(self,x,y):
        x=float(x); y=float(y)
        if not self.ready:
            self.x=self.raw_x=x; self.y=self.raw_y=y; self.ready=True
            return x,y
        da=self._alpha(RING_ONE_EURO_D_CUTOFF)
        self.dx+=da*((x-self.raw_x)-self.dx); self.dy+=da*((y-self.raw_y)-self.dy)
        cutoff_x=RING_ONE_EURO_MIN_CUTOFF+RING_ONE_EURO_BETA*abs(self.dx)/self.dt
        cutoff_y=RING_ONE_EURO_MIN_CUTOFF+RING_ONE_EURO_BETA*abs(self.dy)/self.dt
        self.x+=self._alpha(cutoff_x)*(x-self.x); self.y+=self._alpha(cutoff_y)*(y-self.y)
        self.raw_x=x; self.raw_y=y
        return self.x,self.y
    def predict(self):
        if not self.ready: return None
        self.x+=self.dx; self.y+=self.dy
        return self.x,self.y
    def speed(self): return float(np.hypot(self.dx,self.dy))


class StackAlphaBetaFilter:
    def __init__(self):
        self.ready=False; self.x=self.y=self.vx=self.vy=0.0
    def reset(self):
        self.ready=False; self.x=self.y=self.vx=self.vy=0.0
    def expected(self):
        return (self.x+self.vx,self.y+self.vy) if self.ready else None
    def update(self,mx,my):
        mx=float(mx); my=float(my)
        if not self.ready:
            self.x=mx; self.y=my; self.ready=True
            return self.x,self.y,True,0.0
        px=self.x+self.vx; py=self.y+self.vy
        rx=mx-px; ry=my-py; residual=float(np.hypot(rx,ry))
        if residual>STACK_OUTLIER_GATE_PX:
            self.x=px; self.y=py
            return self.x,self.y,False,residual
        self.x=px+STACK_FILTER_ALPHA*rx; self.y=py+STACK_FILTER_ALPHA*ry
        self.vx+=STACK_FILTER_BETA*rx; self.vy+=STACK_FILTER_BETA*ry
        return self.x,self.y,True,residual
    def predict(self):
        if not self.ready: return None
        self.x+=self.vx; self.y+=self.vy
        return self.x,self.y


RING_SAMPLE_ANGLES=np.linspace(0.0,2.0*np.pi,36,endpoint=False)
RING_SAMPLE_COS=np.cos(RING_SAMPLE_ANGLES); RING_SAMPLE_SIN=np.sin(RING_SAMPLE_ANGLES)


def ring_edge_support(edges,cx,cy,radius):
    eh,ew=edges.shape; support=np.zeros(RING_SAMPLE_ANGLES.shape,np.uint8)
    for delta in (-1,0,1):
        rr=max(1.0,radius+delta)
        xs=np.clip(np.rint(cx+rr*RING_SAMPLE_COS).astype(np.int32),0,ew-1)
        ys=np.clip(np.rint(cy+rr*RING_SAMPLE_SIN).astype(np.int32),0,eh-1)
        support=np.maximum(support,(edges[ys,xs]>0).astype(np.uint8))
    return float(np.mean(support))


def find_ocr_ring_pair(gray, roi=None, digit_poly=None):
    """Detect a concentric ring using the PP-OCR test pipeline.

    Detection is performed on a 0.625 scaled full frame.  ``roi`` and
    ``digit_poly`` are in the display/control coordinate system, so the only
    additional restriction compared with the standalone test is that the
    fitted centre must lie inside the OCR-detected digit-2 ROI.
    """
    h, w = gray.shape[:2]
    scale = RING_DETECT_SCALE
    small = cv2.resize(gray, (max(1, int(round(w * scale))),
                              max(1, int(round(h * scale)))),
                       interpolation=cv2.INTER_AREA)
    edges = cv2.Canny(cv2.GaussianBlur(small, (3, 3), .8), 38, 115)
    if digit_poly is not None:
        poly = np.round(np.asarray(digit_poly, np.float32) * scale).astype(np.int32)
        mask = np.zeros(edges.shape, np.uint8)
        cv2.fillPoly(mask, [poly], 255)
        edges[mask > 0] = 0
    scaled_roi = None
    if roi is not None:
        scaled_roi = tuple(float(value) * scale for value in roi)

    contours, _ = cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    raw = []
    for contour in sorted(contours, key=len, reverse=True)[:90]:
        if len(contour) < 8:
            continue
        bx, by, bw, bh = cv2.boundingRect(contour)
        if min(bw, bh) < 10 or max(bw, bh) > 145:
            continue
        touches_edge = (bx <= 2 or by <= 2 or
                        bx + bw >= small.shape[1] - 2 or
                        by + bh >= small.shape[0] - 2)
        try:
            (cx, cy), (a, b), _ = cv2.fitEllipse(contour)
        except Exception:
            continue
        radius = .25 * (float(a) + float(b))
        ratio = min(a, b) / max(a, b)
        if radius < RING_RADIUS_MIN_PX * scale or radius > RING_RADIUS_MAX_PX * scale:
            continue
        if ratio < (.38 if touches_edge else .58):
            continue
        minimum_arc = .12 if touches_edge else .22
        if cv2.arcLength(contour, True) < minimum_arc * 2.0 * np.pi * radius:
            continue
        if scaled_roi is not None and not (scaled_roi[0] <= cx <= scaled_roi[2] and
                                           scaled_roi[1] <= cy <= scaled_roi[3]):
            continue
        raw.append((float(cx), float(cy), radius))

    groups = []
    for circle in raw:
        for group in groups:
            gx = np.median([item[0] for item in group])
            gy = np.median([item[1] for item in group])
            if np.hypot(circle[0] - gx, circle[1] - gy) <= RING_CENTER_TOLERANCE * scale:
                group.append(circle)
                break
        else:
            groups.append([circle])

    best = None
    best_score = -1.0
    for group in groups:
        ordered = sorted(group, key=lambda item: item[2])
        for i, (ix, iy, inner) in enumerate(ordered):
            for ox, oy, outer in ordered[i + 1:]:
                ratio = inner / max(1.0, outer)
                offset = float(np.hypot(ix - ox, iy - oy))
                if not RING_INNER_OUTER_RATIO_MIN <= ratio <= RING_INNER_OUTER_RATIO_MAX:
                    continue
                if outer - inner < 4.0 or offset > RING_PAIR_CENTER_TOLERANCE * scale:
                    continue
                si = ring_edge_support(edges, ix, iy, inner)
                so = ring_edge_support(edges, ox, oy, outer)
                if si < .19 or so < .19:
                    continue
                score = (3.0 * (si + so) +
                         1.2 * max(0.0, 1.0 - abs(ratio - .55) / .17) -
                         .25 * offset)
                if score > best_score:
                    best_score = score
                    best = (ix / scale, iy / scale, inner / scale,
                            outer / scale, si, so, offset / scale)
    return best


def recognize_digit_in_ring(gray,cx,cy,inner_radius,templates):
    half=max(12,int(round(inner_radius*.72)))
    x1=max(0,int(round(cx))-half); y1=max(0,int(round(cy))-half)
    image_height, image_width = gray.shape[:2]
    x2=min(image_width,int(round(cx))+half+1); y2=min(image_height,int(round(cy))+half+1)
    roi=gray[y1:y2,x1:x2]
    if roi.shape[0]<20 or roi.shape[1]<16: return None
    blur=cv2.GaussianBlur(roi,(3,3),0)
    _,binary=cv2.threshold(blur,0,255,cv2.THRESH_BINARY_INV+cv2.THRESH_OTSU)
    binary=cv2.morphologyEx(binary,cv2.MORPH_OPEN,np.ones((2,2),np.uint8))
    contours,_=cv2.findContours(binary,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
    best=None; best_value=-1.0
    for contour in contours:
        x,y,w,h=cv2.boundingRect(contour); area=float(cv2.contourArea(contour))
        if h<roi.shape[0]*.38 or h>roi.shape[0]*.96 or w<3 or w>roi.shape[1]*.82 or area<25: continue
        distance=np.hypot(x+w/2.0-roi.shape[1]/2.0,y+h/2.0-roi.shape[0]/2.0)
        value=area-2.0*distance
        if value>best_value: best_value=value; best=(x,y,w,h)
    if best is None: return None
    x,y,w,h=best
    # A printed 1 is considerably narrower than 2. Reject it before template
    # matching so a neighbouring ring fragment cannot turn 1 into a false 2.
    if float(w)/max(1.0,float(h))<RING_DIGIT_TWO_ASPECT_MIN: return None
    normalized=normalize_digit(binary,x,y,w,h)
    if normalized is None: return None
    template_vectors,template_labels=templates
    query=normalized.astype(np.float32).reshape(-1); query-=float(np.mean(query))
    query_norm=float(np.linalg.norm(query))
    if query_norm<1e-6: return None
    similarities=np.dot(template_vectors,query/query_norm); scores=[]
    for digit in (1,2,3):
        digit_scores=similarities[template_labels==digit]
        top_count=min(3,int(digit_scores.size))
        scores.append((float(np.mean(np.sort(digit_scores)[-top_count:])),digit))
    scores.sort(reverse=True); score,digit=scores[0]
    second_score=scores[1][0] if len(scores)>1 else -1.0
    if score-second_score<RING_DIGIT_MIN_MARGIN: return None
    return digit,score,(x1+x,y1+y,w,h)


def track_ring_pair_in_roi(gray,previous):
    _,px,py,previous_inner,previous_outer,_,_,_=previous
    image_height, image_width = gray.shape[:2]
    small=cv2.resize(gray,(int(image_width*RING_DETECT_SCALE),
                           int(image_height*RING_DETECT_SCALE)),interpolation=cv2.INTER_AREA)
    sx=int(round(px*RING_DETECT_SCALE)); sy=int(round(py*RING_DETECT_SCALE))
    x1=max(0,sx-RING_ROI_HALF_SIZE); y1=max(0,sy-RING_ROI_HALF_SIZE)
    x2=min(small.shape[1],sx+RING_ROI_HALF_SIZE+1); y2=min(small.shape[0],sy+RING_ROI_HALF_SIZE+1)
    roi=small[y1:y2,x1:x2]
    if roi.shape[0]<32 or roi.shape[1]<32: return None
    edges=cv2.Canny(cv2.GaussianBlur(roi,(3,3),.8),36,110)
    expected_inner=previous_inner*RING_DETECT_SCALE; expected_outer=previous_outer*RING_DETECT_SCALE
    contours,_=cv2.findContours(edges,cv2.RETR_LIST,cv2.CHAIN_APPROX_SIMPLE)
    raw=[]
    for contour in sorted(contours,key=lambda c:len(c),reverse=True)[:32]:
        if len(contour)<7: continue
        try: (cx,cy),(a,b),_=cv2.fitEllipse(contour)
        except Exception: continue
        radius=.25*(float(a)+float(b))
        if min(a,b)/max(a,b)<.45: continue
        if min(abs(radius-expected_inner),abs(radius-expected_outer))>6.0: continue
        # Half-resolution ROI: 15 px permits about 30 full-resolution pixels
        # of movement per frame while the digit-2 lock prevents target swaps.
        if np.hypot((x1+cx)-sx,(y1+cy)-sy)>15.0: continue
        raw.append((float(cx),float(cy),radius))
    if len(raw)<2: return None
    raw=sorted(raw,key=lambda c:min(abs(c[2]-expected_inner),abs(c[2]-expected_outer)))[:12]
    best=None
    for ix,iy,inner in raw:
        for ox,oy,outer in raw:
            if outer<=inner+4.0: continue
            ratio=inner/outer; offset=float(np.hypot(ix-ox,iy-oy))
            if not RING_INNER_OUTER_RATIO_MIN<=ratio<=RING_INNER_OUTER_RATIO_MAX: continue
            if offset>RING_PAIR_CENTER_TOLERANCE*RING_DETECT_SCALE: continue
            si=ring_edge_support(edges,ix,iy,inner); so=ring_edge_support(edges,ox,oy,outer)
            if si<.20 or so<.20: continue
            cx=.5*(ix+ox); cy=.5*(iy+oy); move=np.hypot((x1+cx)-sx,(y1+cy)-sy)
            candidate=(si+so-.10*offset-.015*move,(x1+cx)/RING_DETECT_SCALE,
                       (y1+cy)/RING_DETECT_SCALE,inner/RING_DETECT_SCALE,
                       outer/RING_DETECT_SCALE,si,so,offset/RING_DETECT_SCALE)
            if best is None or candidate[0]>best[0]: best=candidate
    return best


def find_ring_pair(gray,templates,expected_center=None,require_digit=True):
    image_height, image_width = gray.shape[:2]
    small=cv2.resize(gray,(int(image_width*RING_DETECT_SCALE),
                           int(image_height*RING_DETECT_SCALE)),interpolation=cv2.INTER_AREA)
    edges=cv2.Canny(cv2.GaussianBlur(small,(3,3),.8),38,115)
    contours,_=cv2.findContours(edges,cv2.RETR_LIST,cv2.CHAIN_APPROX_SIMPLE); raw=[]
    contours=sorted(contours,key=lambda contour:len(contour),reverse=True)[:90]
    for contour in contours:
        if len(contour)<8: continue
        bx,by,bw,bh=cv2.boundingRect(contour)
        if min(bw,bh)<10 or max(bw,bh)>145: continue
        touches_edge=(bx<=2 or by<=2 or bx+bw>=small.shape[1]-2 or
                      by+bh>=small.shape[0]-2)
        try: (cx,cy),(a,b),_=cv2.fitEllipse(contour)
        except Exception: continue
        radius=.25*(float(a)+float(b)); ratio=min(a,b)/max(a,b)
        if radius<RING_RADIUS_MIN_PX*RING_DETECT_SCALE or radius>RING_RADIUS_MAX_PX*RING_DETECT_SCALE: continue
        if ratio<(.38 if touches_edge else .58): continue
        minimum_arc=.12 if touches_edge else .22
        if cv2.arcLength(contour,True)<minimum_arc*2.0*np.pi*radius: continue
        raw.append((float(cx),float(cy),radius))
    groups=[]
    for circle in raw:
        placed=False
        for group in groups:
            if np.hypot(circle[0]-np.median([v[0] for v in group]),circle[1]-np.median([v[1] for v in group]))<=RING_CENTER_TOLERANCE*RING_DETECT_SCALE:
                group.append(circle); placed=True; break
        if not placed: groups.append([circle])
    candidates=[]
    for group in groups:
        ordered=sorted(group,key=lambda v:v[2])
        for i in range(len(ordered)):
            ix,iy,inner=ordered[i]
            for j in range(i+1,len(ordered)):
                ox,oy,outer=ordered[j]; ratio=inner/max(1.0,outer); offset=float(np.hypot(ix-ox,iy-oy))
                ratio_min = (RING_INNER_OUTER_RATIO_MIN if require_digit
                             else RING3_R2_PAIR_RATIO_MIN)
                ratio_max = (RING_INNER_OUTER_RATIO_MAX if require_digit
                             else RING3_R2_PAIR_RATIO_MAX)
                pair_tolerance = (RING_PAIR_CENTER_TOLERANCE if require_digit
                                  else RING3_R2_PAIR_CENTER_TOLERANCE_PX)
                min_support = .19 if require_digit else RING3_R2_MIN_EDGE_SUPPORT
                if not ratio_min<=ratio<=ratio_max: continue
                if outer-inner<4.0 or offset>pair_tolerance*RING_DETECT_SCALE: continue
                si=ring_edge_support(edges,ix,iy,inner); so=ring_edge_support(edges,ox,oy,outer)
                if si<min_support or so<min_support: continue
                cx=(ix*si+ox*so)/(si+so); cy=(iy*si+oy*so)/(si+so)
                center_prior=max(0.0,1.0-np.hypot(
                    cx-image_width*RING_DETECT_SCALE/2.0,
                    cy-image_height*RING_DETECT_SCALE/2.0)/100.0)
                score=(3.0*(si+so)+1.2*max(0.0,1.0-abs(ratio-.55)/.17)
                       +.3*center_prior-.25*offset)
                if expected_center is not None:
                    distance=np.hypot(cx/RING_DETECT_SCALE-expected_center[0],cy/RING_DETECT_SCALE-expected_center[1])
                    if distance>RING_EXPECTED_GATE_PX: continue
                    score+=1.8*max(0.0,1.0-distance/36.0)
                candidates.append((score,cx/RING_DETECT_SCALE,cy/RING_DETECT_SCALE,
                                   inner/RING_DETECT_SCALE,outer/RING_DETECT_SCALE,si,so,
                                   offset/RING_DETECT_SCALE))
    candidates.sort(key=lambda v:v[0],reverse=True)
    if not require_digit: return candidates[0] if candidates else None
    matched=[]
    # The digit contour can score below a bright neighbouring ring pair.
    # Check the full small candidate set so a valid printed 2 is not dropped
    # merely because it was ranked seventh by edge support.
    for candidate in candidates[:24]:
        result=recognize_digit_in_ring(gray,candidate[1],candidate[2],candidate[3],templates)
        if result is not None and result[0]==2 and result[1]>=DIGIT_RING_MIN_SCORE:
            matched.append((result[1]+.02*candidate[0],candidate))
    return max(matched,key=lambda item:item[0])[1] if matched else None


def ring3_legacy_r2_candidate(gray, templates, expected_center=None, previous=None):
    """Reuse the validated ring-pair/digit-2 acquisition for staged R2 motion.

    The three-ring detector is deliberately not used to acquire the first
    anchor: it requires all three stations and therefore cannot move when R2
    is the only visible ring.  Once the old pair detector has identified the
    printed digit 2, its ROI tracker keeps following that same physical ring.
    """
    detected = None
    digit_identified = previous is not None
    if previous is not None:
        detected = track_ring_pair_in_roi(gray, previous)
    if detected is None:
        # After digit-2 acquisition, recover the same pair locally even if
        # the printed digit is blurred/covered. Keep the spatial and radius
        # gates below; a cleared lock must identify digit 2 again.
        reference = expected_center
        if reference is None and previous is not None:
            reference = previous[1:3]
        if reference is None:
            configured = RING3_R2_INITIAL_CENTER_PX
            if configured is not None:
                reference = configured
            elif hasattr(gray, "shape") and len(gray.shape) >= 2:
                reference = (float(gray.shape[1]) / 2.0,
                             float(gray.shape[0]) / 2.0)
        require_digit = previous is None
        detected = find_ring_pair(gray, templates, reference,
                                  require_digit=require_digit)
        if detected is not None and require_digit:
            digit_identified = True
        if detected is None and require_digit:
            # 数字2可能因反光、运动模糊或缩放过小暂时无法模板匹配。
            # 先取同一双边缘几何候选，交由连续帧门禁确认，避免单帧误锁。
            # Keep the image centre as a ranking prior for the first search,
            # but do not gate the no-digit fallback to that point: R2 may
            # enter the frame off-centre and needs one chance to approach.
            fallback_reference = (reference if (previous is not None or
                               expected_center is not None or
                               configured is not None) else None)
            detected = find_ring_pair(gray, templates, fallback_reference,
                                      require_digit=False)
            digit_identified = False
    if detected is None:
        return None
    score, cx, cy, inner, outer, inner_support, outer_support, offset = detected
    if previous is not None:
        # Old code rejected implausible one-frame jumps before updating its
        # filtered lock.  Restore that invariant for the staged R2 path.
        if (np.hypot(cx - previous[1], cy - previous[2]) >
                RING3_R2_MAX_CENTER_STEP_PX or
                abs(inner - previous[3]) > RING3_R2_MAX_INNER_STEP_PX or
                abs(outer - previous[4]) > RING3_R2_MAX_OUTER_STEP_PX):
            return None
        # Restore Old's radius smoothing; also smooth the center so a noisy
        # contour fit does not command an immediate full chassis correction.
        alpha = 0.42
        cx = previous[1] + alpha * (cx - previous[1])
        cy = previous[2] + alpha * (cy - previous[2])
        inner = previous[3] + alpha * (inner - previous[3])
        outer = previous[4] + alpha * (outer - previous[4])
        detected = (score, cx, cy, inner, outer,
                    inner_support, outer_support, offset)
    support = max(4, int(round(2.0 + 4.0 * min(float(inner_support),
                                                float(outer_support)))))
    return {"center": np.asarray((float(cx), float(cy)), dtype=np.float64),
            "axes": (float(outer) * 2.0, float(outer) * 2.0),
            "angle": 0.0, "diameter": float(outer) * 2.0,
            "support": support, "bands": 3,
            "confidence": min(float(inner_support), float(outer_support)),
            "legacy_digit2": bool(digit_identified), "legacy_score": float(score),
            "legacy_inner_support": float(inner_support),
            "legacy_outer_support": float(outer_support),
            "legacy_offset": float(offset), "legacy_pair": detected}


def ring3_confirm_r2_fallback(candidate, pending_center, pending_frames):
    """连续确认无数字候选后才允许首次R2几何兜底接管运动。"""
    if candidate is None:
        return None, None, 0
    if candidate.get("legacy_digit2", True):
        return candidate, None, 0
    center = np.asarray(candidate.get("center", ()), dtype=np.float64)
    if center.shape != (2,) or not np.all(np.isfinite(center)):
        return None, None, 0
    if pending_center is None:
        return None, center.copy(), 1
    previous = np.asarray(pending_center, dtype=np.float64)
    if previous.shape != (2,) or not np.all(np.isfinite(previous)):
        return None, center.copy(), 1
    if float(np.linalg.norm(center - previous)) > RING3_R2_MAX_CENTER_STEP_PX:
        return None, center.copy(), 1
    frames = min(RING3_R2_FALLBACK_CONFIRM_FRAMES, int(pending_frames) + 1)
    return (candidate if frames >= RING3_R2_FALLBACK_CONFIRM_FRAMES else None,
            center.copy(), frames)


class RingVideoSession:
    """Bounded capture and owned preview buffers for both placement paths.

    Diagnostic counts separate sensor, conversion and display failures. A
    sensor restart changes generation so callers discard old alignment locks.
    """
    def __init__(self, disp, link, width=W, height=H, fps=FPS, prepare_frame=None):
        self.disp, self.link = disp, link
        self.width, self.height, self.fps = width, height, fps
        self.prepare_frame = prepare_frame
        self.cam = None
        self.preview = None
        self.generation = 0
        self.captured = self.displayed = 0
        self.retry_at = self.last_frame = self.last_show = time.ticks_ms()
        self.last_log = self.last_frame
        self.waiting_retry = False
        self.first_frame = True
        self.stage = "open"

    def close(self):
        self.preview = None
        if self.cam is not None:
            release_mipi_camera(self.cam)
            self.cam = None

    def capture(self):
        self.link.service()
        if self.link.mode != VisionMode.RING:
            return None
        now = time.ticks_ms()
        try:
            if self.cam is None:
                if self.waiting_retry and ((now-self.retry_at)&0xFFFFFFFF) < 1000:
                    time.sleep_ms(5)
                    return None
                self.stage = "open"
                self.cam = camera.Camera(self.width,self.height,image.Format.FMT_BGR888,fps=self.fps,buff_num=1)
                self.generation += 1
                self.last_frame = now
                self.first_frame = True
                self.waiting_retry = False
                print("[RING VIDEO] opened generation=%d" % self.generation)
            self.stage = "read"
            maix_frame = self.cam.read(block=False)
            self.link.service()
            if self.link.mode != VisionMode.RING:
                return None
            if maix_frame is None:
                if ((time.ticks_ms()-self.last_frame)&0xFFFFFFFF) >= RING3_FRAME_TIMEOUT_MS:
                    raise RuntimeError("no sensor frame for %dms" % RING3_FRAME_TIMEOUT_MS)
                time.sleep_ms(5)
                return None
            self.stage = "convert"
            # Detection/drawing owns its storage; do not hold the sensor's
            # single zero-copy DMA buffer while displaying or reopening it.
            if self.prepare_frame is None:
                frame = image.image2cv(maix_frame,ensure_bgr=False,copy=True)
            else:
                borrowed = image.image2cv(maix_frame,ensure_bgr=False,copy=False)
                frame = self.prepare_frame(borrowed)
                borrowed = None
            maix_frame = None
            self.last_frame = time.ticks_ms()
            self.captured += 1
            if self.first_frame:
                self.first_frame = False
                print("[RING VIDEO] first frame shape=%s mean=%.1f" %
                      (str(frame.shape), float(np.mean(frame))))
                if self.prepare_frame is None:
                    self.show(frame, force=True)  # Legacy preview before detection.
            return frame
        except Exception as exc:
            print("[RING VIDEO] %s failed: %s; reopen" % (self.stage, exc))
            maix_frame = borrowed = None
            self.close()
            self.retry_at = time.ticks_ms()
            self.waiting_retry = True
            time.sleep_ms(5)
            return None

    def preview_due(self, force=False):
        now = time.ticks_ms()
        if self.link.mode != VisionMode.RING:
            return False
        if not force and ((now-self.last_show)&0xFFFFFFFF) < 80:
            return False
        return True

    def show(self, frame, force=False):
        now = time.ticks_ms()
        if not self.preview_due(force):
            return
        self.last_show = now
        try:
            self.preview = image.cv2image(frame,bgr=True,copy=True)
            self.disp.show(self.preview)
            self.displayed += 1
        except Exception as exc:
            # A failed display must not abort detection or the UART service.
            print("[RING VIDEO] display failed: %s; retry next preview" % exc)
        if ((now-self.last_log)&0xFFFFFFFF) >= 2000:
            print("[RING VIDEO] captured=%d displayed=%d" %
                  (self.captured, self.displayed))
            self.last_log = now


def run_ring_mode_legacy(disp,link):
    video=RingVideoSession(disp,link); generation=0
    history=[]; raw_history=[]; templates=create_ring_digit_templates()
    center_filter=RingCenterOneEuro(); last_ring=None; miss_count=0; frame_index=0
    digit_confirmed=False; digit_match_count=0; digit_miss_count=0
    digit_score=0.0; digit_box=None
    placement_locked=False; locked_ring=None; aligned_frames=0
    ring_clahe=cv2.createCLAHE(clipLimit=2.0,tileGridSize=(8,8))
    try:
        while not app.need_exit() and link.mode==VisionMode.RING:
            link.service()
            # service() may have accepted a mode command.  Do not emit one final
            # RING position after the controller has already switched modes.
            if link.mode!=VisionMode.RING: break
            frame=video.capture()
            if link.mode!=VisionMode.RING: break
            if frame is None:
                link.send_ring_result(False,[(0,0)]*3,0,0)
                link.send_chassis_position(False,0,0,0,0)
                continue
            if generation!=video.generation:
                generation=video.generation
                history=[]; raw_history=[]; center_filter.reset()
                last_ring=locked_ring=None; miss_count=aligned_frames=0
                placement_locked=digit_confirmed=False
                digit_match_count=digit_miss_count=0; digit_box=None; digit_score=0.0
            gray=ring_clahe.apply(cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY))
            frame_index+=1; expected=None
            if placement_locked:
                # Material/arm will cover digit 2 after alignment. Keep the last
                # stable calibrated P2 pose until H723 changes mode or resets it.
                last_ring=locked_ring; miss_count=0; detected=None
            else:
                if history:
                    median=np.median(np.stack(history),axis=0)
                    expected=(float(median[0]),float(median[1]))
                detected=None
                if last_ring is not None: detected=track_ring_pair_in_roi(gray,last_ring)
                if detected is None and (last_ring is None or miss_count>=2):
                    detected=find_ring_pair(gray,templates,expected,
                                            require_digit=not digit_confirmed)
                if detected is not None and last_ring is not None:
                    if (np.hypot(detected[1]-last_ring[1],detected[2]-last_ring[2])>RING_MAX_CENTER_STEP_PX or
                        abs(detected[3]-last_ring[3])>RING_MAX_INNER_STEP_PX or
                        abs(detected[4]-last_ring[4])>RING_MAX_OUTER_STEP_PX): detected=None
                    else:
                        detected=(detected[0],detected[1],detected[2],
                                  last_ring[3]+RING_RADIUS_ALPHA*(detected[3]-last_ring[3]),
                                  last_ring[4]+RING_RADIUS_ALPHA*(detected[4]-last_ring[4]),
                                  detected[5],detected[6],detected[7])
                if detected is not None:
                    raw_history.append(np.asarray((detected[1],detected[2]),np.float32))
                    raw_history=raw_history[-RING_LOCK_RAW_FRAMES:]
                    fx,fy=center_filter.update(detected[1],detected[2])
                    last_ring=(detected[0],fx,fy,detected[3],detected[4],detected[5],detected[6],detected[7])
                    miss_count=0
                else:
                    miss_count+=1; predicted=center_filter.predict()
                    if predicted is not None and last_ring is not None:
                        last_ring=(last_ring[0],predicted[0],predicted[1],last_ring[3],last_ring[4],last_ring[5],last_ring[6],last_ring[7])
                    if miss_count>RING_MISS_HOLD_FRAMES:
                        last_ring=None; center_filter.reset(); history=[]; raw_history=[]
                        digit_confirmed=False; digit_match_count=0; digit_miss_count=0; digit_box=None
            if last_ring is not None and (miss_count==0 or placement_locked):
                history.append(np.asarray((last_ring[1],last_ring[2],last_ring[3],last_ring[4]),np.float32))
                history=history[-RING_STABLE_FRAMES:]
            centers=[]; stability=999.0; stable=False; center=None
            inner_draw=outer_draw=0; inner_support=outer_support=pair_offset=0.0
            if history:
                stack=np.stack(history); median=np.median(stack,axis=0); latest=stack[-1]
                center=(int(round(float(latest[0]))),int(round(float(latest[1]))))
                inner_draw=int(round(float(latest[2]))); outer_draw=int(round(float(latest[3])))
                if len(history)>=RING_STABLE_FRAMES:
                    errors=np.linalg.norm(stack[:,:2]-median[:2],axis=1)
                    stability=float(np.sqrt(np.mean(errors*errors))); worst=float(np.max(errors))
                    stable=(stability<=RING_MAX_JITTER_PX and worst<=RING_MAX_SINGLE_FRAME_ERROR_PX and
                            miss_count<=RING_STABLE_MISS_FRAMES)
                inner_support=last_ring[5]; outer_support=last_ring[6]; pair_offset=last_ring[7]
            raw_rms=999.0; raw_worst=999.0; raw_median=None
            if raw_history:
                raw_stack=np.stack(raw_history); raw_median=np.median(raw_stack,axis=0)
                raw_errors=np.linalg.norm(raw_stack-raw_median,axis=1)
                raw_rms=float(np.sqrt(np.mean(raw_errors*raw_errors)))
                raw_worst=float(np.max(raw_errors))
            raw_stable=(len(raw_history)>=RING_LOCK_RAW_FRAMES and
                        raw_rms<=RING_LOCK_RAW_RMS_PX and
                        raw_worst<=RING_LOCK_RAW_MAX_ERROR_PX)
            filter_speed=center_filter.speed()
            # Digit identity is latched. Rechecking after P2 moves to an image edge
            # or becomes occluded only creates false-negative drop-outs.
            if center is not None and not placement_locked and not digit_confirmed:
                recognized=recognize_digit_in_ring(gray,center[0],center[1],inner_draw,templates)
                if recognized is not None and recognized[0]==2 and recognized[1]>=DIGIT_RING_MIN_SCORE:
                    digit_score=recognized[1]; digit_box=recognized[2]
                    digit_match_count=min(RING_DIGIT_STABLE_FRAMES,digit_match_count+1); digit_miss_count=0
                    if digit_match_count>=RING_DIGIT_STABLE_FRAMES: digit_confirmed=True
                else:
                    digit_miss_count+=1
                    if digit_miss_count>=RING_DIGIT_STABLE_FRAMES:
                        digit_confirmed=False; digit_match_count=0; digit_score=0.0; digit_box=None
            if center is not None: centers=calculate_ring_centers(center)
            tracking_valid=(center is not None and len(centers)==3 and
                            stable and miss_count<=RING_TRACK_MISS_DRIVE_FRAMES)
            # Keep the same confidence definition as the validated test: the
            # weaker of the two ring-edge supports limits the result.
            confidence=(max(0,min(100,int(round(100.0*min(inner_support,outer_support)))))
                        if tracking_valid else 0)
            target=max(1,min(3,int(link.target_ring)))-1
            pos_x=pos_y=ex=ey=0
            # 底盘只用于把实测P2对准夹爪中心；P1/P3由主控根据RING_RESULT驱动机械臂。
            if tracking_valid and center is not None:
                ex=int(round(center[0]-PLACEMENT_ALIGN_CENTER[0])); ey=int(round(center[1]-PLACEMENT_ALIGN_CENTER[1]))
                pos_x,pos_y=image_error_to_chassis_position(
                    ex,ey,PLACEMENT_DEADBAND_X_PX,PLACEMENT_DEADBAND_Y_PX)
                lock_candidate=(stable and raw_stable and
                                filter_speed<=RING_LOCK_MAX_SPEED_PX_FRAME and
                                pos_x==0 and pos_y==0)
                aligned_frames=aligned_frames+1 if lock_candidate else 0
                if (not placement_locked and
                        aligned_frames>=RING_ALIGN_STABLE_FRAMES):
                    lock_values=np.median(np.stack(history),axis=0)
                    lock_values[0]=raw_median[0]; lock_values[1]=raw_median[1]
                    center=(int(round(float(lock_values[0]))),int(round(float(lock_values[1]))))
                    lock_ex=int(round(center[0]-PLACEMENT_ALIGN_CENTER[0]))
                    lock_ey=int(round(center[1]-PLACEMENT_ALIGN_CENTER[1]))
                    if abs(lock_ex)<=PLACEMENT_DEADBAND_X_PX and abs(lock_ey)<=PLACEMENT_DEADBAND_Y_PX:
                        locked_ring=(last_ring[0],float(lock_values[0]),float(lock_values[1]),
                                     float(lock_values[2]),float(lock_values[3]),
                                     last_ring[5],last_ring[6],last_ring[7])
                        placement_locked=True; last_ring=locked_ring; digit_box=None
                        inner_draw=int(round(float(lock_values[2])))
                        outer_draw=int(round(float(lock_values[3])))
                        centers=calculate_ring_centers(center)
                        ex=lock_ex; ey=lock_ey; pos_x=pos_y=0
            else:
                aligned_frames=0
            link.send_ring_result(tracking_valid,(centers+[(0,0)]*3)[:3],confidence,
                                  stability if tracking_valid else 0)
            position_flags=POSITION_FLAG_ALIGNED if placement_locked else 0
            link.send_chassis_position(tracking_valid,pos_x,pos_y,confidence,position_flags)
            cv2.drawMarker(frame,PLACEMENT_ALIGN_CENTER,(255,255,255),cv2.MARKER_CROSS,18,2)
            cv2.circle(frame,PLACEMENT_ALIGN_CENTER,
                       max(PLACEMENT_DEADBAND_X_PX,PLACEMENT_DEADBAND_Y_PX),
                       (255,255,255),1)
            if center is not None:
                cv2.circle(frame,center,inner_draw,(255,0,255),2)
                cv2.circle(frame,center,outer_draw,(0,255,0) if stable else (0,255,255),2)
                cv2.drawMarker(frame,center,(0,0,255),cv2.MARKER_CROSS,16,2)
                cv2.line(frame,PLACEMENT_ALIGN_CENTER,center,(255,0,255),1)
            if digit_box is not None:
                x,y,w,h=digit_box; cv2.rectangle(frame,(x,y),(x+w,y+h),(255,255,0),1)
            if center is not None:
                cv2.putText(frame,"PAIR C=(%d,%d) RI=%d RO=%d"%(
                            center[0],center[1],inner_draw,outer_draw),(4,18),
                            cv2.FONT_HERSHEY_SIMPLEX,.38,
                            (0,255,0) if stable else (0,255,255),1)
                cv2.putText(frame,"SI=%.2f SO=%.2f D=%.1f L=%d/%d J=%.1f M=%d"%(
                            inner_support,outer_support,pair_offset,len(history),
                            RING_STABLE_FRAMES,stability,miss_count),(4,36),
                            cv2.FONT_HERSHEY_SIMPLEX,.40,
                            (0,255,0) if stable else (0,255,255),1)
                cv2.putText(frame,"D%s IMG(%+d,%+d) POS(%+d,%+d) %s P%d"%(
                            "2" if digit_confirmed else "-",ex,ey,pos_x,pos_y,
                            "LOCKED" if placement_locked else
                            ("DRIVE" if tracking_valid else "STOP"),target+1),(4,54),
                            cv2.FONT_HERSHEY_SIMPLEX,.38,
                            (0,255,0) if tracking_valid else (0,165,255),1)
                cv2.putText(frame,"RAW=%.1f/%.1f V=%.2f A=%d/%d"%(
                            raw_rms,raw_worst,filter_speed,
                            min(aligned_frames,RING_ALIGN_STABLE_FRAMES),
                            RING_ALIGN_STABLE_FRAMES),(4,72),
                            cv2.FONT_HERSHEY_SIMPLEX,.35,(255,255,255),1)
            else:
                cv2.putText(frame,"PLACEMENT RING NOT FOUND",(4,20),
                            cv2.FONT_HERSHEY_SIMPLEX,.48,(0,0,255),2)
            video.show(frame)
    finally:
        link.send_chassis_position(False,0,0,0,0)
        frame=None
        video.close()
        time.sleep_ms(100)


# -----------------------------------------------------------------------------
# PP-OCR digit + ring mode (the standalone test pipeline used in production)
# -----------------------------------------------------------------------------
def run_ring_mode_ocr_legacy(disp, link):
    """Run PP-OCR digit gating followed by ROI-constrained ring detection."""
    try:
        ocr = nn.PP_OCR(RING_OCR_MODEL_PATH)
    except Exception as exc:
        print("PP-OCR model load failed: %s" % exc)
        link.send_ring_result(False, [(0, 0)] * 3, 0, 0)
        link.send_chassis_position(False, 0, 0, 0, 0)
        return

    cam = camera.Camera(ocr.input_width(), ocr.input_height(), ocr.input_format())
    cam.skip_frames(20)
    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
    history = []
    held_ring = None
    hold_left = 0
    digit_hits = 0
    digit_misses = 0
    digit_confirmed = False
    placement_locked = False
    locked_ring = None
    aligned_frames = 0
    try:
        while not app.need_exit() and link.mode == VisionMode.RING:
            link.service()
            if link.mode != VisionMode.RING:
                break
            img = cam.read()
            objects = ocr.detect(img)
            source = image.image2cv(img, ensure_bgr=True, copy=False)
            source_h, source_w = source.shape[:2]
            frame = cv2.resize(source, (W, H), interpolation=cv2.INTER_AREA)
            sx, sy = W / float(max(1, source_w)), H / float(max(1, source_h))

            marks = []
            trigger_pts = None
            for obj in objects:
                text = obj.char_str().strip()
                values = obj.box.to_list()
                pts = [values[i] * (sx if i % 2 == 0 else sy)
                       for i in range(8)]
                is_digit = text in RING_OCR_DIGITS
                marks.append((text, pts, is_digit))
                if text == RING_OCR_TRIGGER and trigger_pts is None:
                    trigger_pts = pts

            if trigger_pts is not None:
                digit_hits = min(RING_OCR_HOLD_FRAMES, digit_hits + 1)
                digit_misses = 0
            else:
                digit_misses += 1
                if (not placement_locked and
                        digit_misses >= RING_OCR_HOLD_FRAMES):
                    digit_hits = 0
                    digit_confirmed = False
            if digit_hits >= RING_OCR_HOLD_FRAMES:
                digit_confirmed = True

            gray = clahe.apply(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
            roi_rect = None
            ring = None
            if trigger_pts is not None and not placement_locked:
                cx = sum(trigger_pts[0::2]) / 4.0
                cy = sum(trigger_pts[1::2]) / 4.0
                x0 = int(max(0, min(W - 1, round(cx - RING_OCR_ROI_HALF))))
                y0 = int(max(0, min(H - 1, round(cy - RING_OCR_ROI_HALF))))
                x1 = int(max(0, min(W, round(cx + RING_OCR_ROI_HALF))))
                y1 = int(max(0, min(H, round(cy + RING_OCR_ROI_HALF))))
                roi_rect = (x0, y0, x1, y1)
                digit_poly = None
                if RING_OCR_MASK_DIGIT:
                    digit_poly = [[trigger_pts[0], trigger_pts[1]],
                                  [trigger_pts[2], trigger_pts[3]],
                                  [trigger_pts[4], trigger_pts[5]],
                                  [trigger_pts[6], trigger_pts[7]]]
                ring = find_ocr_ring_pair(gray, roi_rect, digit_poly)
                if ring is not None:
                    held_ring = ring
                    hold_left = RING_OCR_HOLD_FRAMES
            if ring is None and held_ring is not None and hold_left > 0:
                hold_left -= 1
                ring = held_ring
            if placement_locked and locked_ring is not None:
                ring = locked_ring

            if ring is not None:
                history.append(np.asarray(ring[:4], np.float32))
                history = history[-RING_STABLE_FRAMES:]
            elif not placement_locked:
                history = []

            center = None
            stable = False
            stability = 999.0
            inner_support = outer_support = 0.0
            if history:
                values = np.stack(history)
                median = np.median(values, axis=0)
                center = (int(round(float(median[0]))), int(round(float(median[1]))))
                if len(history) >= RING_STABLE_FRAMES:
                    errors = np.linalg.norm(values[:, :2] - median[:2], axis=1)
                    stability = float(np.sqrt(np.mean(errors * errors)))
                    stable = stability <= RING_MAX_JITTER_PX
                inner_support, outer_support = ring[4], ring[5]

            tracking_valid = (digit_confirmed and center is not None and
                              (placement_locked or len(history) >= RING_STABLE_FRAMES))
            confidence = (max(0, min(100, int(round(100 * min(inner_support, outer_support)))))
                          if tracking_valid else 0)
            ex = ey = pos_x = pos_y = 0
            if tracking_valid:
                ex = int(round(center[0] - PLACEMENT_ALIGN_CENTER[0]))
                ey = int(round(center[1] - PLACEMENT_ALIGN_CENTER[1]))
                pos_x, pos_y = image_error_to_chassis_position(
                    ex, ey, PLACEMENT_DEADBAND_X_PX, PLACEMENT_DEADBAND_Y_PX)
                aligned_frames = aligned_frames + 1 if stable and pos_x == 0 and pos_y == 0 else 0
                if not placement_locked and aligned_frames >= RING_ALIGN_STABLE_FRAMES:
                    locked_ring = ring
                    placement_locked = True
                    pos_x = pos_y = 0
            else:
                aligned_frames = 0

            centers = calculate_ring_centers(center) if center is not None else []
            link.send_ring_result(tracking_valid, (centers + [(0, 0)] * 3)[:3],
                                  confidence, stability if tracking_valid else 0)
            link.send_chassis_position(tracking_valid, pos_x, pos_y, confidence,
                                       POSITION_FLAG_ALIGNED if placement_locked else 0)

            for text, pts, is_digit in marks:
                poly = np.asarray([[pts[0], pts[1]], [pts[2], pts[3]],
                                   [pts[4], pts[5]], [pts[6], pts[7]]], np.int32)
                if is_digit:
                    cv2.polylines(frame, [poly], True, (0, 255, 0), 2)
                    cv2.putText(frame, text, (int(pts[6]), int(pts[7] + 12)),
                                cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 255, 0), 1)
            if roi_rect is not None:
                cv2.rectangle(frame, roi_rect[:2], roi_rect[2:], (255, 255, 255), 1)
            cv2.drawMarker(frame, PLACEMENT_ALIGN_CENTER, (255, 255, 255),
                           cv2.MARKER_CROSS, 18, 2)
            if center is not None:
                color = (0, 255, 0) if stable else (0, 255, 255)
                cv2.circle(frame, center, int(round(history[-1][2])), color, 2)
                cv2.circle(frame, center, int(round(history[-1][3])), color, 2)
                cv2.drawMarker(frame, center, (0, 0, 255), cv2.MARKER_CROSS, 16, 2)
                cv2.line(frame, PLACEMENT_ALIGN_CENTER, center, (255, 0, 255), 1)
                cv2.putText(frame, "OCR RING C=(%d,%d) E=(%+d,%+d) %s" %
                            (center[0], center[1], ex, ey,
                             "LOCKED" if placement_locked else "TRACK"),
                            (4, 18), cv2.FONT_HERSHEY_SIMPLEX, .38, color, 1)
            else:
                cv2.putText(frame, "OCR DIGIT 2 / RING NOT FOUND", (4, 20),
                            cv2.FONT_HERSHEY_SIMPLEX, .45, (0, 0, 255), 1)
            disp.show(image.cv2image(frame, bgr=True, copy=False))
    finally:
        link.send_chassis_position(False, 0, 0, 0, 0)
        release_mipi_camera(cam)
        time.sleep_ms(100)


# -----------------------------------------------------------------------------
# Archived single-ring placement stage; retained for legacy regression only.
# The production entry below uses three measured rings without a DIGIT anchor.
# -----------------------------------------------------------------------------
def run_ring_mode_single_legacy(disp, link):
    global PLACEMENT_DIGIT_ANCHOR
    anchor = PLACEMENT_DIGIT_ANCHOR
    if anchor is None:
        # The STM32 mission enters RING directly and expects the camera to find
        # and lock ring 2 in this same mode.  DIGIT is optional diagnostics, not
        # a prerequisite for the placement handshake.
        return run_ring_mode_legacy(disp, link)
    ax, ay = float(anchor[0]), float(anchor[1])
    roi_rect = (max(0, int(round(ax - RING_OCR_ROI_HALF))),
                max(0, int(round(ay - RING_OCR_ROI_HALF))),
                min(W, int(round(ax + RING_OCR_ROI_HALF))),
                min(H, int(round(ay + RING_OCR_ROI_HALF))))
    video = RingVideoSession(disp, link)
    generation = 0
    clahe = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8))
    history = []
    aligned_frames = 0
    placement_locked = False
    locked_centers = None
    try:
        while not app.need_exit() and link.mode == VisionMode.RING:
            link.service()
            if link.mode != VisionMode.RING:
                break
            frame = video.capture()
            if link.mode != VisionMode.RING:
                break
            if frame is None:
                link.send_ring_result(False, [(0,0)]*3, 0, 0)
                link.send_chassis_position(False, 0, 0, 0, 0)
                continue
            if generation != video.generation:
                generation = video.generation
                history = []
                aligned_frames = 0
                placement_locked = False
                locked_centers = None
            gray = clahe.apply(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
            ring = find_ocr_ring_pair(gray, roi_rect, None)
            if placement_locked and locked_centers is not None:
                centers = locked_centers
                center = centers[1]
                stable = True
                stability = 0.0
                confidence = 100
            else:
                center = None
                stable = False
                stability = 999.0
                confidence = 0
                if ring is not None:
                    history.append(np.asarray(ring[:4], np.float32))
                    history = history[-RING_STABLE_FRAMES:]
                else:
                    history = []
                if history:
                    values = np.stack(history)
                    median = np.median(values, axis=0)
                    center = (int(round(float(median[0]))),
                              int(round(float(median[1]))))
                    if len(history) >= RING_STABLE_FRAMES:
                        errors = np.linalg.norm(values[:, :2] - median[:2], axis=1)
                        stability = float(np.sqrt(np.mean(errors * errors)))
                        stable = stability <= RING_MAX_JITTER_PX
                    if ring is not None:
                        confidence = max(0, min(100, int(round(
                            100.0 * min(ring[4], ring[5])))))

            tracking_valid = center is not None and (placement_locked or stable)
            centers = (locked_centers if placement_locked and locked_centers is not None
                       else calculate_ring_centers(center) if center is not None else [])
            ex = ey = pos_x = pos_y = 0
            if tracking_valid:
                ex = int(round(center[0] - PLACEMENT_ALIGN_CENTER[0]))
                ey = int(round(center[1] - PLACEMENT_ALIGN_CENTER[1]))
                pos_x, pos_y = image_error_to_chassis_position(
                    ex, ey, PLACEMENT_DEADBAND_X_PX, PLACEMENT_DEADBAND_Y_PX)
                aligned_frames = (aligned_frames + 1
                                  if stable and pos_x == 0 and pos_y == 0 else 0)
                if not placement_locked and aligned_frames >= RING_ALIGN_STABLE_FRAMES:
                    locked_centers = calculate_ring_centers(center)
                    placement_locked = True
                    centers = locked_centers
                    pos_x = pos_y = 0
            else:
                aligned_frames = 0
                centers = calculate_ring_centers(center) if center is not None else []

            link.send_ring_result(tracking_valid, (centers + [(0, 0)] * 3)[:3],
                                  confidence if tracking_valid else 0,
                                  stability if tracking_valid else 0)
            link.send_chassis_position(tracking_valid, pos_x, pos_y,
                                       confidence if tracking_valid else 0,
                                       POSITION_FLAG_ALIGNED if placement_locked else 0)
            cv2.drawMarker(frame, PLACEMENT_ALIGN_CENTER, (255, 255, 255),
                           cv2.MARKER_CROSS, 18, 2)
            cv2.rectangle(frame, roi_rect[:2], roi_rect[2:], (255, 255, 0), 1)
            if center is not None:
                color = (0, 255, 0) if stable else (0, 255, 255)
                if ring is not None:
                    cv2.circle(frame, center, int(round(ring[2])), color, 2)
                    cv2.circle(frame, center, int(round(ring[3])), color, 2)
                cv2.drawMarker(frame, center, (0, 0, 255), cv2.MARKER_CROSS, 16, 2)
                cv2.line(frame, PLACEMENT_ALIGN_CENTER, center, (255, 0, 255), 1)
                cv2.putText(frame, "RING P2 C=(%d,%d) E=(%+d,%+d) %s" %
                            (center[0], center[1], ex, ey,
                             "LOCKED" if placement_locked else "TRACK"),
                            (4, 18), cv2.FONT_HERSHEY_SIMPLEX, .38, color, 1)
            else:
                cv2.putText(frame, "RING ROI NOT FOUND", (4, 20),
                            cv2.FONT_HERSHEY_SIMPLEX, .45, (0, 0, 255), 1)
            video.show(frame)
    finally:
        link.send_chassis_position(False, 0, 0, 0, 0)
        frame = None
        video.close()
        time.sleep_ms(100)



def run_three_ring_mode(disp, link):
    """Align the middle ring and measured three-ring line in parallel.

    0x30 contains measured centers only. Staged motion uses adjacent 0x22/0x24
    frames with flag 0x02; the updated H723 validates and consumes the pair.
    """
    video = RingVideoSession(disp, link, RING3_CAPTURE_W, RING3_CAPTURE_H,
                             RING3_FPS, ring3_prepare_detection_frame)
    detector = ThreeRingDetector()
    aligner = RingAlignmentTracker()
    generation = 0
    previous = ring3_time.monotonic()
    measured_fps = 0.0
    last_state = None
    frames = 0
    try:
        link.send_chassis_speed(False, 0, 0, 0, 0, RING3_POSITION_FLAG_STAGED)
        link.send_chassis_position(False, 0, 0, 0, 0)
        print("[RING3] direct triple center + line alignment; paired staged motion")
        while not app.need_exit() and link.mode == VisionMode.RING:
            link.service()
            if link.mode != VisionMode.RING:
                break
            frame = video.capture()
            if link.mode != VisionMode.RING:
                break
            if frame is None:
                # Empty nonblocking polls are normal between sensor frames.
                # Only a failed/stalled pipeline discards actual-frame history.
                if video.waiting_retry or video.cam is None:
                    detector = ThreeRingDetector()
                    aligner = RingAlignmentTracker()
                    link.send_ring_result(False, [(0, 0)] * 3, 0, 0)
                    link.send_chassis_speed(False, 0, 0, 0, 0, RING3_POSITION_FLAG_STAGED)
                    link.send_chassis_position(False, 0, 0, 0, 0)
                # Normal 5ms polls between frames must not erase valid motion.
                # H723 expires the last actual frame after 250ms.
                continue
            if generation != video.generation:
                generation = video.generation
                detector = ThreeRingDetector()
                aligner = RingAlignmentTracker()
            detector.r2_anchor = aligner.last_r2
            result = detector.detect(frame)
            result["alignment"] = aligner.update(result, frame.shape)
            link.service()  # Apply a mode change received during detection before publishing.
            if link.mode != VisionMode.RING:
                break
            alignment = result["alignment"]
            valid = alignment["valid"]
            confidence = (max(80, min(100, int(round(result["confidence"] * 100))))
                          if valid else 0)
            centers = result["raw_centers"] if valid else [(0, 0)] * 3
            link.send_ring_result(valid, centers, confidence, result["jitter"] if valid else 0)
            command = ring3_motion_command(alignment)
            result["motion"] = command
            # No service/heartbeat call between the pair: receiver checks sequence.
            link.send_chassis_speed(command["valid"], command["vx"], command["vy"], command["vw"],
                                    command["confidence"], command["flags"])
            link.send_chassis_position(command["valid"], command["pos_x"], command["pos_y"],
                                       command["confidence"], command["flags"])
            now = ring3_time.monotonic()
            instant_fps = 1.0 / max(1e-6, now - previous)
            previous = now
            measured_fps = instant_fps if not frames else .2 * instant_fps + .8 * measured_fps
            # 先判断是否到预览周期，再绘制；跳过的预览不做整帧转换和标注。
            if video.preview_due():
                video.show(ring3_draw_result(frame, result, measured_fps))
            frames += 1
            if frames % RING3_PRINT_EVERY_N_FRAMES == 0 or alignment["state"] != last_state:
                print("[RING3] %s triple=%s motion=%s n=%d/%d A=%s X=%s Y=%s V=(%d,%d) W=%d C=%d t=%.1fms" %
                      (alignment["state"], valid, command["valid"], alignment["count"], alignment["required"],
                       alignment["error_yaw_deg"], alignment["error_x"], alignment["error_y"],
                       command["vx"], command["vy"], command["vw"],
                       command["confidence"], result["processing_ms"]))
                last_state = alignment["state"]
    finally:
        try:
            link.send_ring_result(False, [(0, 0)] * 3, 0, 0)
            link.send_chassis_speed(False, 0, 0, 0, 0, RING3_POSITION_FLAG_STAGED)
            link.send_chassis_position(False, 0, 0, 0, 0)
        finally:
            video.close()
        time.sleep_ms(100)



def run_ring_mode(disp, link):
    """Controller-selected RING mode always uses the three-ring detector."""
    return run_three_ring_mode(disp, link)


# -----------------------------------------------------------------------------
# Printed digit OCR: contour normalization + multi-font template matching
# -----------------------------------------------------------------------------
def normalize_digit(binary,x,y,w,h):
    roi=binary[y:y+h,x:x+w]
    if roi.size==0: return None
    scale=min(26.0/max(1,w),42.0/max(1,h))
    nw=max(1,int(round(w*scale))); nh=max(1,int(round(h*scale)))
    resized=cv2.resize(roi,(nw,nh),interpolation=cv2.INTER_AREA)
    canvas=np.zeros((48,32),np.uint8)
    ox=(32-nw)//2; oy=(48-nh)//2
    canvas[oy:oy+nh,ox:ox+nw]=resized
    return canvas


def rotate_ring_digit_template(template,angle):
    padded=np.zeros((72,72),np.uint8)
    y0=(72-template.shape[0])//2; x0=(72-template.shape[1])//2
    padded[y0:y0+template.shape[0],x0:x0+template.shape[1]]=template
    matrix=cv2.getRotationMatrix2D((35.5,35.5),float(angle),1.0)
    rotated=cv2.warpAffine(padded,matrix,(72,72),flags=cv2.INTER_LINEAR,
                           borderMode=cv2.BORDER_CONSTANT,borderValue=0)
    points=cv2.findNonZero(rotated)
    if points is None: return template
    x,y,w,h=cv2.boundingRect(points)
    return normalize_digit(rotated,x,y,w,h)


def create_ring_digit_templates():
    vectors=[]; labels=[]
    for digit in (1,2,3):
        for font in (cv2.FONT_HERSHEY_SIMPLEX,cv2.FONT_HERSHEY_DUPLEX,
                     cv2.FONT_HERSHEY_TRIPLEX):
            source=np.zeros((90,70),np.uint8); text=str(digit)
            size,_=cv2.getTextSize(text,font,2.0,4)
            origin=((70-size[0])//2,(90+size[1])//2)
            cv2.putText(source,text,origin,font,2.0,255,4,cv2.LINE_AA)
            points=cv2.findNonZero(source); x,y,w,h=cv2.boundingRect(points)
            upright=normalize_digit(source,x,y,w,h)
            for angle in RING_DIGIT_ROTATION_ANGLES:
                template=rotate_ring_digit_template(upright,angle)
                vector=template.astype(np.float32).reshape(-1)
                vector-=float(np.mean(vector))
                vector/=max(1e-6,float(np.linalg.norm(vector)))
                vectors.append(vector); labels.append(digit)
    return np.stack(vectors),np.asarray(labels,np.int8)


def create_digit_templates():
    templates=[]
    for digit in range(10):
        variants=[]
        for font in (cv2.FONT_HERSHEY_SIMPLEX,cv2.FONT_HERSHEY_DUPLEX):
            source=np.zeros((90,70),np.uint8)
            text=str(digit); size,_=cv2.getTextSize(text,font,2.0,4)
            origin=((70-size[0])//2,(90+size[1])//2)
            cv2.putText(source,text,origin,font,2.0,255,4,cv2.LINE_AA)
            points=cv2.findNonZero(source)
            x,y,w,h=cv2.boundingRect(points)
            variants.append(normalize_digit(source,x,y,w,h))
        templates.append(variants)
    return templates


def recognize_digit(frame,templates,required_digit=None):
    gray=cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
    gray=cv2.GaussianBlur(gray,(3,3),0)
    _,binary=cv2.threshold(gray,0,255,cv2.THRESH_BINARY_INV+cv2.THRESH_OTSU)
    binary=cv2.morphologyEx(binary,cv2.MORPH_OPEN,np.ones((2,2),np.uint8))
    contours,_=cv2.findContours(binary,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
    best=None
    for contour in contours:
        x,y,w,h=cv2.boundingRect(contour); area=cv2.contourArea(contour)
        if not 18<=h<=190 or not 4<=w<=130 or area<45: continue
        if x<4 or y<4 or x+w>=W-4 or y+h>=H-4: continue
        aspect=float(w)/max(1,h)
        if not 0.10<=aspect<=1.25: continue
        normalized=normalize_digit(binary,x,y,w,h)
        if normalized is None: continue
        digit_scores=[]
        for digit,variants in enumerate(templates):
            score=max(float(cv2.matchTemplate(normalized,t,cv2.TM_CCOEFF_NORMED)[0,0]) for t in variants)
            digit_scores.append((score,digit))
        score,digit=max(digit_scores)
        if required_digit is not None and digit!=required_digit: continue
        # Prefer large, central characters when several text-like objects exist.
        center_bonus=max(0.0,1.0-np.sqrt(((x+w/2-W/2)/(W/2))**2+
                                         ((y+h/2-H/2)/(H/2))**2))
        total=.86*score+.14*center_bonus
        if best is None or total>best[0]: best=(total,digit,x,y,w,h,score)
    return best,binary


def run_digit_mode_legacy(disp,link):
    cam=camera.Camera(W,H,image.Format.FMT_BGR888,fps=FPS,buff_num=1)
    cam.skip_frames(12); templates=create_digit_templates(); last_digit=-1; stable_count=0
    try:
        while not app.need_exit() and link.mode==VisionMode.DIGIT:
            link.service()
            if link.mode!=VisionMode.DIGIT: break
            frame=image.image2cv(cam.read(),ensure_bgr=False,copy=False)
            result,_=recognize_digit(frame,templates)
            valid=False; digit=255; cx=cy=w=h=confidence=0
            if result is not None:
                _,digit,x,y,w,h,raw_score=result
                confidence=max(0,min(100,int(round((raw_score+1.0)*50.0))))
                stable_count=stable_count+1 if digit==last_digit else 1; last_digit=digit
                valid=confidence>=DIGIT_MIN_CONFIDENCE and stable_count>=DIGIT_STABLE_FRAMES
                cx=x+w//2; cy=y+h//2
                cv2.rectangle(frame,(x,y),(x+w,y+h),(0,255,0) if valid else (0,255,255),2)
            else:
                last_digit=-1; stable_count=0
            link.send_digit_result(valid,digit,cx,cy,w,h,confidence,
                                   1 if stable_count>=DIGIT_STABLE_FRAMES else 0)
            cv2.putText(frame,"DIGIT=%s VALID=%d CONF=%d STABLE=%d/%d"%(
                        str(digit) if digit!=255 else "-",int(valid),confidence,
                        min(stable_count,DIGIT_STABLE_FRAMES),DIGIT_STABLE_FRAMES),(4,18),
                        cv2.FONT_HERSHEY_SIMPLEX,.42,(0,255,0),1)
            disp.show(image.cv2image(frame,bgr=True,copy=False))
    finally:
        release_mipi_camera(cam)
        time.sleep_ms(100)


def run_digit_mode(disp, link):
    """PP-OCR replacement for the legacy contour/template digit detector."""
    global PLACEMENT_DIGIT_ANCHOR
    if nn is None:
        return run_digit_mode_legacy(disp, link)
    try:
        ocr = nn.PP_OCR(RING_OCR_MODEL_PATH)
    except Exception as exc:
        print("PP-OCR model load failed: %s" % exc)
        link.send_digit_result(False, 255, 0, 0, 0, 0, 0, 0)
        return
    cam = camera.Camera(ocr.input_width(), ocr.input_height(), ocr.input_format())
    cam.skip_frames(12)
    last_digit = None
    stable_count = 0
    try:
        while not app.need_exit() and link.mode == VisionMode.DIGIT:
            link.service()
            if link.mode != VisionMode.DIGIT:
                break
            img = cam.read()
            objects = ocr.detect(img)
            source = image.image2cv(img, ensure_bgr=True, copy=False)
            source_h, source_w = source.shape[:2]
            frame = cv2.resize(source, (W, H), interpolation=cv2.INTER_AREA)
            sx, sy = W / float(max(1, source_w)), H / float(max(1, source_h))
            selected = None
            for obj in objects:
                text = obj.char_str().strip()
                if text not in RING_OCR_DIGITS:
                    continue
                values = obj.box.to_list()
                pts = [values[i] * (sx if i % 2 == 0 else sy) for i in range(8)]
                area = abs((pts[2] - pts[0]) * (pts[5] - pts[1]))
                if selected is None or area > selected[0]:
                    selected = (area, int(text), pts)
            valid = False
            digit = 255
            cx = cy = width = height = confidence = 0
            if selected is not None:
                _, digit, pts = selected
                x_values, y_values = pts[0::2], pts[1::2]
                x0, x1 = int(min(x_values)), int(max(x_values))
                y0, y1 = int(min(y_values)), int(max(y_values))
                width, height = max(0, x1 - x0), max(0, y1 - y0)
                cx, cy = x0 + width // 2, y0 + height // 2
                stable_count = stable_count + 1 if digit == last_digit else 1
                last_digit = digit
                confidence = 100
                # The placement protocol uses digit 2 as the anchor.  Digits 1
                # and 3 remain visible in the diagnostic stream but never arm
                # the placement lock.
                valid = digit == 2 and stable_count >= DIGIT_STABLE_FRAMES
                if valid:
                    PLACEMENT_DIGIT_ANCHOR = (cx, cy, width, height)
                cv2.rectangle(frame, (x0, y0), (x1, y1),
                              (0, 255, 0) if valid else (0, 255, 255), 2)
                cv2.putText(frame, str(digit), (x0, max(12, y0 - 4)),
                            cv2.FONT_HERSHEY_SIMPLEX, .5,
                            (0, 255, 0) if valid else (0, 255, 255), 1)
            else:
                last_digit = None
                stable_count = 0
            link.send_digit_result(valid, digit, cx, cy, width, height,
                                   confidence, 1 if valid else 0)
            cv2.putText(frame, "PP-OCR DIGIT=%s VALID=%d STABLE=%d/%d" %
                        (str(digit) if digit != 255 else "-", int(valid),
                         min(stable_count, DIGIT_STABLE_FRAMES), DIGIT_STABLE_FRAMES),
                        (4, 18), cv2.FONT_HERSHEY_SIMPLEX, .42,
                        (0, 255, 0) if valid else (0, 255, 255), 1)
            disp.show(image.cv2image(frame, bgr=True, copy=False))
    finally:
        release_mipi_camera(cam)
        time.sleep_ms(100)


# -----------------------------------------------------------------------------
# TRACK mode: follow -> range -> two-frame GRAB_READY
# -----------------------------------------------------------------------------
def read_latest_camera_frame(cam, max_drop=TRACK_MAX_DROPPED_FRAMES):
    """读取最新可用帧，有限丢弃排队旧帧，避免控制使用滞后画面。"""
    try:
        frame = cam.read(block=False)
    except TypeError:
        # 兼容不支持 block 参数的旧固件/主机桩；生产 MaixCAM 使用非阻塞接口。
        return cam.read()
    if frame is None:
        return None
    for _ in range(max(0, int(max_drop))):
        newer = cam.read(block=False)
        if newer is None:
            break
        frame = newer
    return frame


def track_frame_is_stale(now_ms, last_frame_ms,
                         timeout_ms=TRACK_FRAME_STALE_TIMEOUT_MS):
    """判断 TRACK 最近一次采集帧是否已经过期。"""
    return (last_frame_ms is not None and
            ((int(now_ms) - int(last_frame_ms)) & 0xFFFFFFFF) >= int(timeout_ms))


def raw_material_roi_end(image_height):
    """把原图排除车轮的 Y 边界换算为输入图行数，向下取整且不拉伸画面。"""
    bottom_y = int(RAW_MATERIAL_ROI_BOTTOM_Y_PX)
    end = int(image_height) * bottom_y // H
    if not 2 <= bottom_y <= H or end < 1:
        # 配置错误走 TRACK 既有异常停车流程，避免误退回全幅识别。
        raise ValueError("RAW_MATERIAL_ROI_BOTTOM_Y_PX 必须在 2..%d 内" % H)
    return end


def raw_material_detection_view(image):
    """仅返回原料区上方识别视图；底部车轮不进入 HSV、LAB 或运动检测。"""
    return image[:raw_material_roi_end(image.shape[0]), :]


def draw_raw_material_roi(frame):
    """只标记预览中的禁用区；识别裁剪已完成，不对检测输入填黑。"""
    end = raw_material_roi_end(frame.shape[0])
    if end < frame.shape[0]:
        frame[end:, :] //= 3
        cv2.rectangle(frame, (0, end), (frame.shape[1]-1, end), (0, 165, 255), 1)
        cv2.putText(frame, "RAW ROI Y<%d" % RAW_MATERIAL_ROI_BOTTOM_Y_PX,
                    (4, min(frame.shape[0]-5, end+16)),
                    cv2.FONT_HERSHEY_SIMPLEX, .38, (0, 165, 255), 1)


def track_material(disp, task, link, target_color_override=None,
                   return_after_grab=False):
    cam=None
    maix_img=frame=small=motion_gray=hsv=lab=preview=None
    previous_token=None; rgb_failed=False
    follow_guard=RawFollowGuard()
    tracked_color=0
    filtered=None; previous_center=None; previous_center_ms=0; target_speed=0.0
    target_speed_samples=[]
    target_motion_direction_frames=0
    previous_target_dx=0.0; previous_target_dy=0.0
    previous_observed_center=None
    target_center_history=[]
    target_direction_reversals=0
    full_locked=False
    previous_gray=None; motion_score=0.0
    motion_frames=0; stop_frames=0; align_frames=0; grab_align_frames=0
    stationary_target_frames=0; partial_target_frames=0; partial_approach_blocked=False; target_miss_frames=0
    turntable_state=STATE_WAIT_MOTION; grab_sent=False
    grab_snapshot=None; grab_attempts=0; last_grab_ms=0
    # 首帧允许在固定工作窗内逼近；转盘运动状态仅作诊断。
    # 离窗、单次预算和抓取预测由 follow_guard 独立处理。
    approach_allowed=True
    # 上一帧实际下发的非零底盘逼近命令。底盘移动会让目标在画面中
    # 向对中点移动，这种受控位移不能被误判为转盘重新启动。
    last_drive_command_active=False
    last_ms=time.ticks_ms(); fps_value=0.0
    last_position_send_ms=0
    last_frame_ms=None; stale_reported=False
    display_frame_count=0
    try:
      cam=camera.Camera(W,H,image.Format.FMT_BGR888,fps=FPS,buff_num=1)
      cam.skip_frames(TRACK_WARMUP_FRAMES)
      while not app.need_exit():
        link.service()
        now=time.ticks_ms()
        if link.mode!=VisionMode.TRACK:
            return {VisionMode.QR:"qr",VisionMode.RING:"ring",
                    VisionMode.DIGIT:"digit",VisionMode.STACK:"stack"}.get(link.mode,"idle")
        ctx=link.batch_context
        batch_active=ctx.owns_track
        active=link.mode==VisionMode.TRACK
        # Every batch item gets a fresh visual target and may correct the
        # chassis position.  The lower controller still stops the chassis when
        # GRAB_READY is accepted, so this does not permit motion during pickup.
        chassis_locked=False
        # The lower controller sends the active colour explicitly.  If that
        # command is temporarily unavailable, preserve QR sequence order:
        # e.g. 561 means 5 first, rather than reverse-mapping position P1.
        qr_target_color = int(task[0][0]) if task and task[0] else 0
        target_color = (int(target_color_override)
                        if target_color_override in PROFILES else
                        (link.target_color if link.target_color in PROFILES else
                         qr_target_color))
        if batch_active and ctx.index<3:
            target_color=ctx.colors[ctx.index]
        token=(ctx.session,ctx.index) if batch_active else (0,target_color,link.target_color_generation)
        if token!=previous_token:
            previous_token=token
            follow_guard=RawFollowGuard()
            previous_center_ms=0; motion_score=0.0
            last_position_send_ms=0
            last_frame_ms=None; stale_reported=False
            tracked_color=0
            filtered=None; previous_center=None; previous_gray=None; full_locked=False
            target_speed=0.0; target_speed_samples=[]
            target_motion_direction_frames=0
            previous_target_dx=previous_target_dy=0.0
            previous_observed_center=None
            target_center_history=[]
            target_direction_reversals=0
            motion_frames=stop_frames=align_frames=grab_align_frames=0
            stationary_target_frames=partial_target_frames=0; partial_approach_blocked=False; target_miss_frames=0
            turntable_state=STATE_WAIT_MOTION; grab_sent=False
            grab_snapshot=None; grab_attempts=0; last_grab_ms=0
            approach_allowed=True
            last_drive_command_active=False
        maix_img=read_latest_camera_frame(cam, TRACK_MAX_DROPPED_FRAMES)
        if maix_img is None:
            if batch_active and ctx.state == "WAIT_ARM":
                # 等待机械臂确认期间仍维持原有握手重发和零位保持，
                # 摄像头暂时没有新帧不能撤销已确认的抓取快照。
                if ((now-last_grab_ms)&0xFFFFFFFF)>=GRAB_READY_REPEAT_MS:
                    link.send_grab_ready(True,*grab_snapshot); last_grab_ms=now
                if ((now-last_position_send_ms)&0xFFFFFFFF)>=POSITION_SEND_INTERVAL_MS:
                    link.send_chassis_position(True, 0, 0, ctx.snapshot[8], POSITION_FLAG_ALIGNED)
                    last_position_send_ms=now
                time.sleep_ms(1)
                continue
            follow_guard.update(now, valid=False, fresh=False, x_mm=0, y_mm=0, grab_window=False)
            if track_frame_is_stale(now, last_frame_ms) and not stale_reported:
                # 视觉帧过期时撤销旧位置，避免底盘继续执行滞后误差。
                if not batch_active:
                    link.send_track_result(False, 0, 0, 0, 0, 0, 0, 0)
                stale_reported=True
            if track_frame_is_stale(now, last_frame_ms) and ((now-last_position_send_ms)&0xFFFFFFFF)>=POSITION_SEND_INTERVAL_MS:
                link.send_chassis_position(False, 0, 0, 0, 0)
                last_position_send_ms=now
            time.sleep_ms(1)
            continue
        last_frame_ms=time.ticks_ms()
        stale_reported=False
        frame=image.image2cv(maix_img,ensure_bgr=False,copy=False)
        if batch_active and ctx.state in ("WAIT_ARM","FINISHED","FAILED"):
            if ctx.state=="WAIT_ARM":
                if ((now-last_grab_ms)&0xFFFFFFFF)>=GRAB_READY_REPEAT_MS:
                    link.send_grab_ready(True,*grab_snapshot); last_grab_ms=now
                if ((now-last_position_send_ms)&0xFFFFFFFF)>=POSITION_SEND_INTERVAL_MS:
                    link.send_chassis_position(True,0,0,ctx.snapshot[8],POSITION_FLAG_ALIGNED)
                    last_position_send_ms=now
            display_frame_count=(display_frame_count+1)%TRACK_PREVIEW_INTERVAL_FRAMES
            if display_frame_count==0:
                cv2.putText(frame,"B%d S%d I%d %s"%(ctx.batch,ctx.session,ctx.index,ctx.state),
                            (4,18),cv2.FONT_HERSHEY_SIMPLEX,.42,(0,255,0),1)
                draw_raw_material_roi(frame)
                preview=image.cv2image(frame,bgr=True,copy=False)
                disp.show(preview); preview=None
            continue
        small=cv2.resize(frame,(160,120),interpolation=cv2.INTER_AREA)
        # 先裁掉底部车轮，再做所有粗定位、局部/全幅回退和运动判断。
        # 只取顶部，不缩放剩余图像，后续中心乘 2 的原图坐标还原保持有效。
        small=raw_material_detection_view(small)
        # Reuse the detector's half-resolution image for motion estimation;
        # converting the full 320x240 frame a second time needlessly steals
        # CPU from the UART/control loop and increases preview latency.
        motion_gray=cv2.resize(cv2.cvtColor(small,cv2.COLOR_BGR2GRAY),(80,60),
                               interpolation=cv2.INTER_AREA)
        instant_motion=0.0
        if previous_gray is not None:
            # Remove the frame-wide brightness shift caused by auto exposure;
            # retain only spatial changes caused by the turntable/material.
            delta=motion_gray.astype(np.int16)-previous_gray.astype(np.int16)
            delta=delta-int(np.median(delta))
            instant_motion=float(np.mean(np.abs(delta)))
            motion_score=.45*instant_motion+.55*motion_score
        previous_gray=motion_gray
        # 首次搜索整幅有效 ROI；全幅回退也只使用这份已排除车轮的输入。
        # 不完整目标仍沿用现有跟踪、逼近和夹取确认约束。
        expected=(filtered[0]/2.0,filtered[1]/2.0) if full_locked and filtered is not None else None
        hsv=cv2.cvtColor(small,cv2.COLOR_BGR2HSV)
        coarse_center=(coarse_material_center(
            hsv, PROFILES[target_color][1], expected)
            if target_color in PROFILES else None)
        lab=cv2.cvtColor(small,cv2.COLOR_BGR2LAB)
        roi_half=tracking_material_roi_half(
            full_locked=full_locked,
            target_speed=target_speed,
            target_miss_frames=target_miss_frames)
        # QR/current-command order is authoritative. Never acquire an old or
        # auxiliary color while the current target is outside the frame.
        detected=detect_turntable_materials(lab, [target_color], tracked_color,
                                            expected, hsv,
                                            candidate_center=coarse_center,
                                            local_roi_half=roi_half)
        found=None; partial=False
        if target_color in detected:
            tracked_color=target_color
            found,partial=detected[target_color]
        else:
            tracked_color=0
        valid=active and found is not None
        full_valid=valid and not partial
        if full_valid: full_locked=True
        selected_is_target=valid and tracked_color==target_color
        if tracked_color in PROFILES:
            name,_,color=PROFILES[tracked_color]
        else:
            name,_,color=PROFILES[target_color]
        ex=ey=pos_x=pos_y=confidence=0
        cx=cy=0.0
        instant_target=0.0
        target_motion_jitter=False
        target_static_jitter=False
        approach_motion_expected=False
        target_was_missing=False
        for candidate_color,(candidate,candidate_partial) in detected.items():
            _,box_x,box_y,box_w,box_h= candidate[:5]
            box_x,box_y,box_w,box_h=[value*2 for value in (box_x,box_y,box_w,box_h)]
            candidate_name,_,candidate_draw=PROFILES[candidate_color]
            cv2.rectangle(frame,(box_x,box_y),(box_x+box_w,box_y+box_h),candidate_draw,
                          2 if candidate_color==tracked_color else 1)
            cv2.putText(frame,"%s%s"%(candidate_name,"*" if candidate_color==target_color else ""),
                        (box_x,max(12,box_y-3)),cv2.FONT_HERSHEY_SIMPLEX,.32,
                        candidate_draw,1)
        if valid:
            (score,x,y,w,h,det_cx,det_cy,ellipse_cx,ellipse_cy,
             ellipse_w,ellipse_h,ellipse_angle,fit_quality)=found
            x,y,w,h=[v*2 for v in (x,y,w,h)]
            current=np.array((det_cx*2.0,det_cy*2.0),np.float32)
            filtered=current if filtered is None else .58*current+.42*filtered
            cx,cy=filtered.tolist(); ex,ey=int(round(cx-MATERIAL_ALIGN_CENTER[0])),int(round(cy-MATERIAL_ALIGN_CENTER[1]))
            pos_x,pos_y=image_error_to_chassis_position(ex,ey)
            confidence=(max(0,min(35,int(round(score*100)))) if partial else
                        max(0,min(100,int(round(score*100)))))
            # Preserve whether this complete contour follows an occlusion;
            # restart detection below must see that boundary before the miss
            # counter is cleared for the new observation.
            target_was_missing=(target_miss_frames > 0)
            if full_valid and previous_center is not None and previous_center_ms:
                dt=max(0.001,((now-previous_center_ms)&0xFFFFFFFF)/1000.0)
                displacement=float(np.sqrt((cx-previous_center[0])**2+
                                            (cy-previous_center[1])**2))
                # Never erase small displacement before dividing by elapsed
                # time: 1 px / 40 ms is still 25 px/s, not a stopped target.
                # Center smoothing + the velocity median handle isolated noise.
                instant_target=displacement/dt
                dx=float(cx-previous_center[0]); dy=float(cy-previous_center[1])
                if (previous_target_dx*previous_target_dx +
                        previous_target_dy*previous_target_dy > 0.0 and
                        dx*previous_target_dx + dy*previous_target_dy > 0.0):
                    target_motion_direction_frames += 1
                else:
                    target_motion_direction_frames = 1
                direction_reversed=(
                    previous_target_dx*previous_target_dx +
                    previous_target_dy*previous_target_dy > 0.0 and
                    dx*previous_target_dx + dy*previous_target_dy <= 0.0)
                if direction_reversed:
                    target_direction_reversals += 1
                previous_target_dx=dx; previous_target_dy=dy
                target_motion_jitter=(
                    direction_reversed and
                    displacement <= TARGET_JITTER_MAX_STEP_PX and
                    (previous_observed_center is None or
                     float(np.linalg.norm(current-previous_observed_center)) <=
                     1.5*TARGET_JITTER_MAX_STEP_PX))
                previous_observed_center=current.copy()
                target_center_history.append(current.copy())
                target_center_history=target_center_history[-TARGET_STATIC_JITTER_HISTORY_FRAMES:]
                if len(target_center_history) >= TARGET_STATIC_JITTER_HISTORY_FRAMES:
                    history_points=np.stack(target_center_history)
                    history_span=float(np.linalg.norm(
                        np.max(history_points,axis=0)-np.min(history_points,axis=0)))
                    history_drift=float(np.linalg.norm(
                        history_points[-1]-history_points[0]))
                    target_static_jitter=(
                        target_direction_reversals >= 2 and
                        history_span >= TARGET_STATIC_JITTER_MIN_SPREAD_PX and
                        history_span <= TARGET_STATIC_JITTER_SPREAD_PX and
                        history_drift <= TARGET_STATIC_JITTER_MAX_NET_DRIFT_PX)
                    target_motion_jitter = target_motion_jitter or target_static_jitter
                target_speed_samples.append(instant_target)
                target_speed_samples=target_speed_samples[-TARGET_SPEED_MEDIAN_FRAMES:]
                median_speed=float(np.median(np.asarray(target_speed_samples,np.float32)))
                # A short median rejects one-frame center noise; the higher new
                # sample weight removes the long tail that delayed stop detection.
                target_speed=.62*median_speed+.38*target_speed
                # 只有在上一帧确实驱动底盘、且目标径向误差在收敛时，
                # 才把高速位移视为底盘造成的画面运动。转盘重启通常
                # 不会持续沿着对中方向收敛，因此仍会触发重启保护。
                previous_distance=float(np.hypot(
                    previous_center[0]-MATERIAL_ALIGN_CENTER[0],
                    previous_center[1]-MATERIAL_ALIGN_CENTER[1]))
                current_distance=float(np.hypot(
                    cx-MATERIAL_ALIGN_CENTER[0],
                    cy-MATERIAL_ALIGN_CENTER[1]))
                radial_closing=(previous_distance-current_distance)/dt
                approach_motion_expected=(
                    last_drive_command_active and
                    not target_was_missing and
                    radial_closing >= max(
                        APPROACH_RADIAL_MIN_CLOSING_PX_S,
                        APPROACH_RADIAL_CLOSING_RATIO*instant_target))
            if full_valid:
                partial_approach_blocked=False
                # A fresh target re-arms chassis following even if a prior
                # turntable restart had revoked the old stop-based permission.
                approach_allowed=True
                if selected_is_target:
                    target_miss_frames=0
                    partial_target_frames=0
                    if (previous_center_ms == 0 or
                            instant_target < TARGET_RESTART_SPEED_PX_S or
                            target_motion_jitter):
                        stationary_target_frames += 1
                    else:
                        stationary_target_frames=0
                previous_center=(cx,cy); previous_center_ms=now
            elif valid and selected_is_target and partial:
                # Partial contours still carry a usable center for chassis
                # approach. They no longer wait for a turntable stop; the
                # grab gate below still requires two in-window observations.
                partial_approach_blocked=False
                approach_allowed=True
                target_miss_frames=0
                if (previous_center_ms == 0 or
                        instant_target < TARGET_RESTART_SPEED_PX_S or
                        target_motion_jitter):
                    partial_target_frames=min(partial_target_frames + 1, 8)
                else:
                    partial_target_frames=0
                previous_center=(cx,cy); previous_center_ms=now
            elif not valid:
                # A partial contour still provides a usable continuity
                # boundary. Keep the last complete centre across this brief
                # observation so the next complete frame can expose a real
                # restart displacement; clear history only when the target is
                # actually absent.
                previous_center=None; previous_center_ms=0; target_speed_samples=[]
                target_motion_direction_frames=0
                previous_target_dx=previous_target_dy=0.0
                previous_observed_center=None
                target_center_history=[]
                target_direction_reversals=0
            cv2.rectangle(frame,(x,y),(x+w,y+h),color,2)
            # MaixCAM OpenCV does not expose the RotatedRect overload reliably.
            # Explicit ellipse axes are radii; fitEllipse axes above are diameters
            # on the half-resolution image, so their unscaled values are the radii
            # after drawing on the 2x full-resolution frame.
            cv2.ellipse(frame,(int(round(ellipse_cx*2)),int(round(ellipse_cy*2))),
                        (max(1,int(round(ellipse_w))),max(1,int(round(ellipse_h)))),
                        float(ellipse_angle),0,360,(255,128,0),1)
            cv2.drawMarker(frame,(int(cx),int(cy)),(0,255,255),cv2.MARKER_CROSS,12,2)
            cv2.putText(frame,"%s %s E(%+d,%+d) FIT=%.2f"%(
                        name,"PARTIAL" if partial else "FULL",ex,ey,fit_quality),(4,38),
                        cv2.FONT_HERSHEY_SIMPLEX,.45,color,1)
        if not full_valid:
            # 一帧 partial/遮挡不能等同于转盘重新启动：静止物块可能在补光、
            # 底盘微调或曝光变化时短暂失去完整轮廓。连续超过允许漏检帧数后，
            # 才撤销逼近许可；完整帧中的明确运动仍由速度阈值立即撤销。
            partial_approach_observation = target_observation_is_usable_for_approach(
                valid=valid, selected_is_target=selected_is_target,
                partial=partial)
            if partial_approach_observation:
                # Partial contours remain usable position feedback. They must
                # not consume the missing-target budget during approach.
                target_miss_frames = 0
            else:
                target_miss_frames += 1
                if target_miss_frames > MATERIAL_SWITCH_MISS_FRAMES:
                    approach_allowed=False
                    stationary_target_frames=0
                    target_speed_samples=[]; target_speed=0.0
                    previous_center=None; previous_center_ms=0
                    target_center_history=[]
                    target_direction_reversals=0
            turntable_state=STATE_WAIT_MOTION
            stop_frames=motion_frames=align_frames=0
            if not partial_approach_observation:
                grab_align_frames=0
            full_locked=False
            if not valid: filtered=None

        # The chassis itself moves the camera during approach.  That creates
        # whole-image optical flow even when the material is stationary.  Once
        # a complete target is available, its centre motion is the authoritative
        # turntable signal; use whole-image motion only while the target is not
        # selected or is temporarily occluded.
        target_motion_moving=(selected_is_target and full_valid and
                              target_speed>=TARGET_START_SPEED_PX_S and
                              target_motion_direction_frames >= TARGET_DIRECTION_CONFIRM_FRAMES and
                              not approach_motion_expected)
        target_motion_restart=(selected_is_target and full_valid and
                               target_speed>=TARGET_RESTART_SPEED_PX_S and
                               (not approach_motion_expected or
                                target_was_missing))
        scene_motion_moving=((not selected_is_target) and
                             motion_score>=MOTION_START_SCORE)
        moving_signal=target_motion_moving or scene_motion_moving
        if turntable_state in (STATE_WAIT_MOTION,STATE_ROTATING,STATE_STOP_CANDIDATE):
            motion_frames=motion_frames+1 if moving_signal else 0
            if motion_frames>=MOTION_CONFIRM_FRAMES:
                turntable_state=STATE_ROTATING; stop_frames=0; grab_sent=False
            # Initial zero speed is insufficient; a stationary target needs
            # a complete multi-frame history before the stopped transition.
            stationary_target_ready=(selected_is_target and
                                     stationary_target_frames >= TARGET_SPEED_MEDIAN_FRAMES)
            target_motion_stopped=(full_valid and
                                   len(target_speed_samples)>=TARGET_SPEED_MEDIAN_FRAMES and
                                   (target_motion_jitter or
                                    (instant_target<=TARGET_STOP_SPEED_PX_S and
                                     target_speed<=TARGET_STOP_SPEED_PX_S)))
            scene_motion_stopped=(selected_is_target or
                                  (instant_motion<=MOTION_STOP_SCORE and
                                   motion_score<=MOTION_STOP_SCORE))
            stopped_signal=((turntable_state!=STATE_WAIT_MOTION or stationary_target_ready) and
                            target_motion_stopped and scene_motion_stopped)
            if stopped_signal:
                stop_frames+=1
                if stop_frames<STOP_CONFIRM_FRAMES: turntable_state=STATE_STOP_CANDIDATE
                else:
                    turntable_state=STATE_STOPPED
                    approach_allowed=True
            else:
                # Do not throw away all stationary evidence for one noisy frame.
                # Clear it immediately only when motion is unambiguous.
                clear_stop=(target_motion_restart or scene_motion_moving)
                stop_frames=0 if clear_stop else max(0,stop_frames-1)
                if turntable_state==STATE_STOP_CANDIDATE and stop_frames==0:
                    turntable_state=STATE_ROTATING
        elif turntable_state in (STATE_STOPPED,STATE_GRAB_SENT):
            # Re-arm only when both independent visual signals show clear motion.
            restart_signal=((full_valid and
                             target_speed>=TARGET_RESTART_SPEED_PX_S and
                             not approach_motion_expected) or
                            ((not selected_is_target) and
                             motion_score>=MOTION_RESTART_SCORE))
            if restart_signal:
                # Keep following the fresh visual centre while the turntable
                # rotates. The state is retained for diagnostics only.
                motion_frames+=1
                if motion_frames>=MOTION_CONFIRM_FRAMES:
                    if turntable_state == STATE_STOPPED:
                        turntable_state=STATE_ROTATING
                        stop_frames=align_frames=0
                    # Once GRAB_READY has been sent, retain its latched
                    # snapshot while the lower controller performs the grab.
            else:
                motion_frames=0

        # 转盘运动估计保留作诊断，不作为跟随/夹取必须等待的条件。
        table_stopped=(full_valid and turntable_state in (STATE_STOPPED,STATE_GRAB_SENT) and
                       len(target_speed_samples)>=TARGET_SPEED_MEDIAN_FRAMES and
                       (target_motion_jitter or
                        (instant_target<=TARGET_STOP_SPEED_PX_S and
                         target_speed<=TARGET_STOP_SPEED_PX_S)) and
                       (selected_is_target or
                        (instant_motion<=MOTION_STOP_SCORE and
                         motion_score<=MOTION_STOP_SCORE)))
        aligned=table_stopped and pos_x==0 and pos_y==0
        align_frames=align_frames+1 if aligned else 0
        align_stable=align_frames>=ALIGN_STABLE_FRAMES
        # Grab authorization follows the selected visual target directly.
        # The turntable stop estimate remains diagnostic; it is not a gate.
        frame_fresh=not track_frame_is_stale(time.ticks_ms(), last_frame_ms)
        # 用当前未滤波中心检查出口/夹取，避免滤波拖尾在目标离开后仍授权。
        raw_ex = float(current[0])-MATERIAL_ALIGN_CENTER[0] if valid else 0.0
        raw_ey = float(current[1])-MATERIAL_ALIGN_CENTER[1] if valid else 0.0
        follow_allowed, grab_align_stable = follow_guard.update(
            now, valid=selected_is_target, fresh=frame_fresh,
            x_mm=raw_ex*CAMERA_MM_PER_PIXEL_X,
            y_mm=raw_ey*CAMERA_MM_PER_PIXEL_Y,
            grab_window=(selected_is_target and image_error_within_grab_deadband(ex,ey) and
                         image_error_within_grab_deadband(raw_ex,raw_ey)))
        # Only the requested color may drive the chassis or authorize a grab.
        # Chassis alignment and grab alignment are separate: the former keeps
        # the approach loop stable, while the latter uses the tighter first-
        # batch center window requested for the actual grab.
        # 当前没有有效 ToF 距离；不把占位零值当安全测距输入。
        ready=(selected_is_target and grab_align_stable)
        flags=((GRAB_FLAG_ALIGNED if grab_align_stable else 0) |
               (GRAB_FLAG_TURNTABLE_STOPPED if table_stopped else 0))
        if ready and not grab_sent:
            grab_snapshot=(tracked_color,
                           0,
                           ex,ey,confidence,flags)
            link.send_grab_ready(True,*grab_snapshot)
            grab_sent=True; turntable_state=STATE_GRAB_SENT
            grab_attempts=1; last_grab_ms=now
            if return_after_grab and not batch_active:
                # The lower controller owns the actual arm action. Returning
                # here lets the workflow consume the next color event instead
                # of waiting for the turntable to rotate again in this call.
                time.sleep_ms(100)
                return "picked"
        elif (turntable_state==STATE_GRAB_SENT and grab_snapshot is not None and
              (batch_active or grab_attempts<GRAB_READY_REPEAT_COUNT) and
              ((now-last_grab_ms)&0xFFFFFFFF)>=GRAB_READY_REPEAT_MS):
            # GRAB_READY has no ACK in the existing protocol.  Repeat the exact
            # latched snapshot a few times so one noisy UART frame cannot deadlock
            # the workflow.  The payload never changes between repeats.
            link.send_grab_ready(True,*grab_snapshot)
            grab_attempts+=1; last_grab_ms=now

        track_flags=GRAB_FLAG_TURNTABLE_STOPPED if table_stopped else 0
        # Require the current target and multi-frame alignment confirmation.
        position_locked=selected_is_target and align_stable
        position_flags=POSITION_FLAG_ALIGNED if position_locked else 0
        # Batch mode consumes 0x26/0x25; keep the legacy 0x20 diagnostic frame
        # for single-target mode without adding redundant UART traffic to a batch.
        if not batch_active:
            link.send_track_result(valid,tracked_color if valid else 0,ex,ey,0,0,
                                   confidence,track_flags)
        # Approach and grab readiness are deliberately separate. A fresh,
        # matching contour may authorize chassis motion immediately; GRAB_READY
        # only requires two fresh in-window observations.
        # Stop the chassis once the grab window is reached.  This matters when
        # the requested grab tolerance is wider than the legacy approach
        # deadband: GRAB_READY must not be consumed while a non-zero position
        # command is still active.
        # A newly selected target can drive immediately before any motion
        # history is populated. The policy no longer waits for a stop state;
        # frame freshness and target presence remain the invalidation gates.
        stable_partial_target=(selected_is_target and partial and
                               not partial_approach_blocked and
                               turntable_state in (STATE_WAIT_MOTION, STATE_STOP_CANDIDATE) and
                               partial_target_frames >= 2 and
                               target_speed < TARGET_RESTART_SPEED_PX_S)
        approach_stationary = table_stopped or stable_partial_target or (
            turntable_state in (STATE_WAIT_MOTION, STATE_STOP_CANDIDATE) and
            selected_is_target and full_valid and
            stationary_target_frames >= TARGET_SPEED_MEDIAN_FRAMES and
            (target_static_jitter or
             ((target_speed < TARGET_RESTART_SPEED_PX_S or
               not target_speed_samples) and
              instant_target < TARGET_RESTART_SPEED_PX_S))
        ) or (turntable_state in (STATE_STOPPED, STATE_GRAB_SENT) and
              selected_is_target and full_valid and
              last_drive_command_active and approach_motion_expected)
        drive_valid=batch_drive_allowed(
            selected_is_target=selected_is_target,
            full_valid=(full_valid or
                        (valid and not partial_approach_blocked)),
            approach_allowed=(approach_allowed and follow_allowed),
            chassis_locked=chassis_locked,
            approach_stationary=approach_stationary,
            frame_fresh=frame_fresh,
            stationary_target_frames=stationary_target_frames,
            target_speed=target_speed,
            target_motion_moving=target_motion_moving,
            target_was_missing=target_was_missing,
            grab_align_stable=grab_align_stable,
            partial_target_frames=partial_target_frames,
            approach_valid=(valid and selected_is_target and
                            not partial_approach_blocked),
        )
        drive_confidence=confidence if drive_valid else 0
        if ((now-last_position_send_ms)&0xFFFFFFFF)>=POSITION_SEND_INTERVAL_MS:
            link.send_chassis_position(drive_valid,pos_x,pos_y,drive_confidence,position_flags)
            last_drive_command_active=bool(
                drive_valid and (pos_x != 0 or pos_y != 0))
            last_position_send_ms=now

        instant=1000.0/max(1,(now-last_ms)&0xFFFFFFFF); last_ms=now
        fps_value=instant if fps_value==0 else .15*instant+.85*fps_value
        cv2.drawMarker(frame,MATERIAL_ALIGN_CENTER,(255,255,255),cv2.MARKER_CROSS,18,2)
        cv2.putText(frame,"TARGET=%d SEEN=%d %s FOUND=%d FPS=%.1f"%(
                    target_color,tracked_color,name,int(valid),fps_value),(4,18),
                    cv2.FONT_HERSHEY_SIMPLEX,.42,(0,255,0),1)
        task_text=("B%d S%d I%d COLORS=%s"%(ctx.batch,ctx.session,ctx.index,ctx.colors)
                   if batch_active else "TASK=%s"%(task if task else "NONE"))
        cv2.putText(frame,task_text,(4,58),
                    cv2.FONT_HERSHEY_SIMPLEX,.36,(0,255,0),1)
        cv2.putText(frame,"POS X=%+d Y=%+d mm"%(pos_x,pos_y),(4,78),
                    cv2.FONT_HERSHEY_SIMPLEX,.38,(0,255,255),1)
        cv2.putText(frame,"STATE=%s DRIVE=%d M=%.1f T=%.1f A=%d/%d"%(
                    follow_guard.reason,int(drive_valid),motion_score,
                    target_speed,min(align_frames,ALIGN_STABLE_FRAMES),ALIGN_STABLE_FRAMES),(4,118),
                    cv2.FONT_HERSHEY_SIMPLEX,.36,(255,255,0),1)
        display_frame_count=(display_frame_count+1)%TRACK_PREVIEW_INTERVAL_FRAMES
        if display_frame_count==0:
            draw_raw_material_roi(frame)
            preview=image.cv2image(frame,bgr=True,copy=False)
            disp.show(preview); preview=None
    except Exception:
        rgb_failed=True
        traceback.print_exc()
        failed_session=link.batch_context.session
        try:
            link.send_chassis_position(False,0,0,0,0)
            link.send_error(2)
        except Exception:
            traceback.print_exc()
        link.batch_context.fail()
        try:
            error_frame=np.zeros((H,W,3),np.uint8)
            cv2.putText(error_frame,"CAMERA ERROR - WAITING FOR EXIT",(4,112),
                        cv2.FONT_HERSHEY_SIMPLEX,.45,(0,0,255),1)
            disp.show(image.cv2image(error_frame,bgr=True,copy=True))
        except Exception:
            traceback.print_exc()
        while not app.need_exit():
            link.service()
            if link.mode!=VisionMode.TRACK or link.batch_context.session!=failed_session:
                return "mode_changed"
            time.sleep_ms(20)
    finally:
        # End every zero-copy image/preview reference before closing the sensor.
        preview=lab=hsv=motion_gray=small=frame=maix_img=None
        previous_gray=None
        if not rgb_failed and link.batch_context.owns_track:
            link.batch_context.cancel()
        release_mipi_camera(cam)
        cam=None
# -----------------------------------------------------------------------------
# STACK mode
# -----------------------------------------------------------------------------
def first_batch_p2_color(task):
    if not task or len(task)<2: return 0
    try: return int(task[0][list(task[1]).index(2)])
    except (ValueError,IndexError,TypeError): return 0


def stack_material_expected(predicted=None):
    """Return the P2 prior in the half-resolution STACK detection image."""
    if predicted is not None:
        return (float(predicted[0]), float(predicted[1]))
    return (MATERIAL_ALIGN_CENTER[0] / 2.0,
            MATERIAL_ALIGN_CENTER[1] / 2.0)


def stack_target_mask(lab, target_color, hsv=None):
    """Build one color-agnostic STACK mask with LAB/HSV acquisition fallback."""
    mask = make_lab_mask(lab, LAB_PROFILES[target_color])
    if (hsv is not None and target_color in PROFILES and
            cv2.countNonZero(mask) < STACK_LAB_FALLBACK_MIN_PIXELS):
        # LAB remains authoritative when it has enough support.  When lighting
        # leaves only a small LAB fragment, HSV restores the lit/shadow side for
        # every color before the shape and P2 association checks run.
        mask = mask | material_mask(hsv, PROFILES[target_color][1])
    if target_color == 5:
        # Black material can move outside the calibrated narrow LAB profile
        # under the ring light.  Keep the fallback dark and nearly neutral so
        # the subsequent P2 centre gate cannot select the dark table or P1/P3.
        dark_neutral = (
            (lab[:, :, 0] <= STACK_BLACK_L_MAX) &
            (np.abs(lab[:, :, 1].astype(np.int16) - 128)
             <= STACK_BLACK_CHROMA_TOL) &
            (np.abs(lab[:, :, 2].astype(np.int16) - 128)
             <= STACK_BLACK_CHROMA_TOL)
        )
        mask = mask | (dark_neutral.astype(np.uint8) * 255)
    return mask


def stack_material_observation(mask, expected=None, acquiring=False):
    """Return ``(candidate, partial, reason)`` for one STACK frame.

    Initial acquisition uses a wider P2 association gate so the chassis can
    approach an off-center object.  Once the filter is tracking, the narrower
    gate prevents P1/P3 from replacing the target.  Partial compact blobs may
    drive approach but never satisfy the final lock condition.
    """
    gate_px = (STACK_ACQUIRE_CENTER_GATE_PX if acquiring else
               STACK_TARGET_CENTER_GATE_PX)
    if cv2.countNonZero(mask) <= 0:
        return None, False, "MASK_EMPTY"
    found = best_lab_material(mask, expected, gate_px)
    if found is not None:
        return found, False, "FULL"
    partial = partial_material(mask, expected, gate_px)
    if partial is not None:
        return partial, True, "PARTIAL"
    if expected is not None and best_lab_material(mask, None) is not None:
        return None, False, "GATE_REJECT"
    return None, False, "FIT_FAILED"


def run_stack_mode(disp,task,link,target_color=None,return_after_lock=False):
    target_color = (int(target_color) if target_color in LAB_PROFILES
                    else first_batch_p2_color(task))
    if target_color not in PROFILES:
        link.send_chassis_position(False,0,0,0,0)
        return
    name=LAB_PROFILES[target_color]["name"]
    draw_color=LAB_PROFILES[target_color]["draw"]
    cam=camera.Camera(W,H,image.Format.FMT_BGR888,fps=FPS,buff_num=1)
    cam.skip_frames(20)
    history=[]; center_filter=StackAlphaBetaFilter(); miss_count=0
    partial_history=False
    aligned_frames=0; chassis_locked=False; locked_center=None
    try:
        while not app.need_exit() and link.mode==VisionMode.STACK:
            link.service()
            # Avoid one stale STACK position frame after a mode switch was ACKed.
            if link.mode!=VisionMode.STACK: break
            frame=image.image2cv(cam.read(),ensure_bgr=False,copy=False)
            cv2.drawMarker(frame,MATERIAL_ALIGN_CENTER,(255,255,255),
                           cv2.MARKER_CROSS,20,2)
            cv2.circle(frame,MATERIAL_ALIGN_CENTER,
                       max(PLACEMENT_DEADBAND_X_PX,PLACEMENT_DEADBAND_Y_PX),
                       (255,255,255),1)
            if chassis_locked:
                center=locked_center
                ex=center[0]-MATERIAL_ALIGN_CENTER[0]
                ey=center[1]-MATERIAL_ALIGN_CENTER[1]
                link.send_chassis_position(True,0,0,100,POSITION_FLAG_ALIGNED)
                cv2.drawMarker(frame,center,(0,0,255),cv2.MARKER_CROSS,14,2)
                cv2.line(frame,MATERIAL_ALIGN_CENTER,center,(255,0,255),1)
                cv2.putText(frame,"STACK LOCKED %s E(%+d,%+d) CMD(0,0)"%(
                            name,ex,ey),(4,20),cv2.FONT_HERSHEY_SIMPLEX,.42,
                            (0,255,0),1)
                cv2.putText(frame,"READY FOR ARM PLACEMENT",(4,42),
                            cv2.FONT_HERSHEY_SIMPLEX,.42,(0,255,0),1)
                disp.show(image.cv2image(frame,bgr=True,copy=False))
                if return_after_lock:
                    return "aligned"
                continue

            small=cv2.resize(frame,(160,120),interpolation=cv2.INTER_AREA)
            predicted=center_filter.expected()
            expected=stack_material_expected(
                (predicted[0]/2.0,predicted[1]/2.0)
                if predicted is not None else None)
            lab=cv2.cvtColor(small,cv2.COLOR_BGR2LAB)
            hsv=cv2.cvtColor(small,cv2.COLOR_BGR2HSV)
            mask=stack_target_mask(lab,target_color,hsv)
            partial=False
            reason="FULL"
            if center_filter.ready:
                # Keep the strict tracking call explicit: once P2 is acquired,
                # the narrow gate protects against a same-color P1/P3 contour.
                found=best_lab_material(mask,expected,STACK_TARGET_CENTER_GATE_PX)
                if found is None:
                    found,partial,reason=stack_material_observation(
                        mask,expected,acquiring=False)
            else:
                found,partial,reason=stack_material_observation(
                    mask,expected,acquiring=True)
            if found is None:
                aligned_frames=0; miss_count+=1; predicted=center_filter.predict()
                if predicted is not None and miss_count<=STACK_MISS_HOLD_FRAMES:
                    center=(int(round(predicted[0])),int(round(predicted[1])))
                    ex=center[0]-MATERIAL_ALIGN_CENTER[0]; ey=center[1]-MATERIAL_ALIGN_CENTER[1]
                    pos_x,pos_y=image_error_to_chassis_position(
                        ex,ey,PLACEMENT_DEADBAND_X_PX,PLACEMENT_DEADBAND_Y_PX)
                    link.send_chassis_position(True,pos_x,pos_y,
                                               max(10,60-15*miss_count),0)
                    cv2.drawMarker(frame,center,(0,165,255),cv2.MARKER_CROSS,14,2)
                    cv2.putText(frame,"STACK PREDICT M=%d/%d E(%+d,%+d) CMD(%+d,%+d)"%(
                                miss_count,STACK_MISS_HOLD_FRAMES,ex,ey,pos_x,pos_y),(4,20),
                                cv2.FONT_HERSHEY_SIMPLEX,.38,(0,165,255),1)
                else:
                    history=[]; partial_history=False; center_filter.reset()
                    link.send_chassis_position(False,0,0,0,0)
                    cv2.putText(frame,name+" P2 %s"%reason,(4,20),
                                cv2.FONT_HERSHEY_SIMPLEX,.45,(0,0,255),2)
                disp.show(image.cv2image(frame,bgr=True,copy=False))
                continue

            (score,x,y,w,h,core_x,core_y,ellipse_x,ellipse_y,
             ellipse_w,ellipse_h,ellipse_angle,fit)=found
            x,y,w,h=[value*2 for value in (x,y,w,h)]
            measured=np.asarray((core_x*2.0,core_y*2.0),np.float32)
            fx,fy,accepted,residual=center_filter.update(measured[0],measured[1])
            if accepted:
                miss_count=0
                if partial:
                    # A partial blob is valid for approach only; require a new
                    # run of complete contours before final placement lock.
                    history=[]; partial_history=True; aligned_frames=0
                    history.append(np.asarray((fx,fy),np.float32))
                else:
                    if partial_history:
                        history=[]; partial_history=False
                    history.append(np.asarray((fx,fy),np.float32))
            else:
                miss_count+=1; aligned_frames=0
                if miss_count>STACK_MISS_HOLD_FRAMES:
                    center_filter.reset(); history=[]; partial_history=False
                    fx,fy,accepted,residual=center_filter.update(measured[0],measured[1])
                    miss_count=0; history.append(np.asarray((fx,fy),np.float32))
            history=history[-STACK_STABLE_FRAMES:]
            stack=np.stack(history); median=np.median(stack,axis=0)
            center=(int(round(float(fx))),int(round(float(fy))))
            errors=np.linalg.norm(stack-median,axis=1)
            rms=float(np.sqrt(np.mean(errors*errors))); worst=float(np.max(errors))
            stable=(not partial and accepted and len(history)>=STACK_STABLE_FRAMES and
                    rms<=STACK_MAX_RMS_JITTER_PX and
                    worst<=STACK_MAX_SINGLE_ERROR_PX)
            ex=center[0]-MATERIAL_ALIGN_CENTER[0]
            ey=center[1]-MATERIAL_ALIGN_CENTER[1]
            pos_x,pos_y=image_error_to_chassis_position(
                ex,ey,PLACEMENT_DEADBAND_X_PX,PLACEMENT_DEADBAND_Y_PX)
            aligned=stable and pos_x==0 and pos_y==0
            aligned_frames=aligned_frames+1 if aligned else 0
            ready=aligned_frames>=STACK_ALIGN_STABLE_FRAMES
            confidence=max(0,min(35 if partial else 100,
                                 int(round(score*100.0))))
            if ready:
                chassis_locked=True; locked_center=center; pos_x=pos_y=0
            link.send_chassis_position(accepted or miss_count<=STACK_MISS_HOLD_FRAMES,
                                       pos_x,pos_y,confidence,
                                       POSITION_FLAG_ALIGNED if ready else 0)
            cv2.rectangle(frame,(x,y),(x+w,y+h),draw_color,2)
            cv2.ellipse(frame,(int(round(ellipse_x*2)),int(round(ellipse_y*2))),
                        (max(1,int(round(ellipse_w))),max(1,int(round(ellipse_h)))),
                        float(ellipse_angle),0,360,(255,128,0),1)
            cv2.drawMarker(frame,center,(0,0,255),cv2.MARKER_CROSS,14,2)
            cv2.line(frame,MATERIAL_ALIGN_CENTER,center,(255,0,255),1)
            state="LOCK" if ready else ("ALIGNED" if aligned else
                  ("STABLE" if stable else "APPROACH"))
            cv2.putText(frame,"STACK B1P2=%s C=(%d,%d) E(%+d,%+d)"%(
                        name,center[0],center[1],ex,ey),(4,20),
                        cv2.FONT_HERSHEY_SIMPLEX,.39,draw_color,1)
            cv2.putText(frame,"CMD(%+d,%+d) L=%d/%d A=%d/%d %s"%(
                        pos_x,pos_y,len(history),STACK_STABLE_FRAMES,aligned_frames,
                        STACK_ALIGN_STABLE_FRAMES,state),(4,42),
                        cv2.FONT_HERSHEY_SIMPLEX,.38,(0,255,255),1)
            cv2.putText(frame,"RMS=%.2f RES=%.1f CONF=%d %s"%(
                        rms,residual,confidence,reason),(4,64),
                        cv2.FONT_HERSHEY_SIMPLEX,.38,(255,255,255),1)
            disp.show(image.cv2image(frame,bgr=True,copy=False))
    finally:
        link.send_chassis_position(False,0,0,0,0)
        release_mipi_camera(cam)
        time.sleep_ms(100)


def run_idle_mode(disp,link):
    """Keep a low-rate preview alive, without running detection or control."""
    cam=maix_img=frame=preview=None
    display_failed=False; outputs_invalidated=False
    canvas=np.zeros((H,W,3),np.uint8)
    cv2.putText(canvas,"IDLE - CAMERA RETRY",(28,112),
                cv2.FONT_HERSHEY_SIMPLEX,.50,(255,255,255),1)
    next_preview_ms=next_camera_retry_ms=time.ticks_ms()
    last_frame_ms=next_preview_ms
    try:
        while not app.need_exit() and link.mode==VisionMode.IDLE:
            link.service()
            # A mode ACK must not be followed by one stale IDLE image/capture.
            if link.mode!=VisionMode.IDLE: break
            if not outputs_invalidated:
                link.send_chassis_position(False,0,0,0,0)
                link.send_distance_result(False,0,0,0)
                outputs_invalidated=True
            now=time.ticks_ms()
            if ((now-next_preview_ms)&0xFFFFFFFF)>=0x80000000:
                time.sleep_ms(20)
                continue
            next_preview_ms=(now+IDLE_PREVIEW_INTERVAL_MS)&0xFFFFFFFF
            frame=maix_img=None
            if cam is None and ((now-next_camera_retry_ms)&0xFFFFFFFF)<0x80000000:
                try:
                    cam=camera.Camera(W,H,image.Format.FMT_BGR888,fps=10,buff_num=1)
                    last_frame_ms=time.ticks_ms()
                except Exception:
                    traceback.print_exc()
                    next_camera_retry_ms=(now+IDLE_CAMERA_RETRY_MS)&0xFFFFFFFF
            if cam is not None:
                try:
                    # Never let a stalled sensor block UART or mode changes.
                    maix_img=cam.read(block=False)
                    if maix_img is not None:
                        last_frame_ms=time.ticks_ms()
                        # Own the preview pixels across sensor/display changes.
                        frame=image.image2cv(maix_img,ensure_bgr=False,copy=True)
                        maix_img=None
                        cv2.putText(frame,"IDLE - PREVIEW ONLY",(4,18),
                                    cv2.FONT_HERSHEY_SIMPLEX,.42,(0,255,255),1)
                    elif ((time.ticks_ms()-last_frame_ms)&0xFFFFFFFF)>=IDLE_FRAME_TIMEOUT_MS:
                        raise RuntimeError("IDLE camera frame timeout")
                except Exception:
                    traceback.print_exc()
                    frame=maix_img=None
                    release_mipi_camera(cam); cam=None
                    next_camera_retry_ms=(now+IDLE_CAMERA_RETRY_MS)&0xFFFFFFFF
            try:
                # A temporary missing frame must not erase the last live image.
                if frame is not None or preview is None:
                    preview=image.cv2image(frame if frame is not None else canvas,
                                           bgr=True,copy=True)
                disp.show(preview)
                display_failed=False
            except Exception:
                # Preview failures are diagnostic only; keep UART/mode handling
                # running and retry the display at the next preview interval.
                if not display_failed: traceback.print_exc()
                display_failed=True
            time.sleep_ms(20)
    finally:
        preview=frame=maix_img=None
        release_mipi_camera(cam)


def wait_color_signal(disp, link, expected_color=0):
    """Wait for one queued TARGET_COLOR event and return its color id."""
    while not app.need_exit():
        link.service()
        color = link.pop_target_color_event()
        if color in COLOR_IDS:
            if expected_color in COLOR_IDS and color != expected_color:
                print("TARGET_COLOR %d differs from QR order %d; ignored" %
                      (color, expected_color))
                continue
            return color
        if link.mode in (VisionMode.IDLE, VisionMode.QR):
            return None
        time.sleep_ms(10)
    return None


def run_pick_batch(disp, link, task, batch_index):
    """Pick three materials in the QR-defined order for one batch."""
    colors = task[0 if batch_index == 0 else 2]
    for pick_index, expected_color in enumerate(colors):
        color = wait_color_signal(disp, link, int(expected_color))
        if color is None:
            return "mode_changed"
        if link.mode != VisionMode.TRACK:
            return "mode_changed"
        result = track_material(disp, task, link,
                                target_color_override=int(expected_color),
                                return_after_grab=True)
        if result != "picked":
            return result
    return "batch_picked"


def run_stack_batch(disp, link, task, batch_index):
    """Stack the second batch, consuming one color signal per placement."""
    colors = task[2]
    for pick_index, expected_color in enumerate(colors):
        color = wait_color_signal(disp, link, int(expected_color))
        if color is None:
            return "mode_changed"
        if link.mode != VisionMode.STACK:
            return "mode_changed"
        result = run_stack_mode(disp, task, link, color,
                                return_after_lock=True)
        if app.need_exit():
            return "exit"
        if result != "aligned":
            return "mode_changed"
        if link.mode != VisionMode.STACK and pick_index < len(colors) - 1:
            return "mode_changed"
    return "batch_stacked"


# -----------------------------------------------------------------------------
# Application entry point
# -----------------------------------------------------------------------------
if pinmap.set_pin_function("A16","UART0_TX")!=0 or pinmap.set_pin_function("A17","UART0_RX")!=0:
    raise RuntimeError("UART0 pin mapping failed")
link=VisionDataInterface(MaixUart(UART_DEVICE,UART_BAUD))
link.open()
disp=display.Display()
task=None
startup_usb_preview=True
qr_result_waiting=False
try:
    while not app.need_exit():
        link.service()
        # A QR_RESULT is an acknowledged hand-off, not a request to scan the
        # same code again.  Keep the decoded task latched while the H723
        # consumes it, returns the DM/lift to the travel posture, and switches
        # the camera to TRACK.  Re-entering scan_task here reopens /dev/video*
        # and can overwrite the pending QR ACK with a new sequence every loop.
        if qr_result_waiting:
            if link.mode != VisionMode.QR:
                qr_result_waiting = False
            else:
                time.sleep_ms(20)
                continue
        # STM32 owns the mission state machine.  This process only services the
        # currently selected vision mode; it never advances PICK/TEMP phases.
        if link.mode not in (VisionMode.IDLE, VisionMode.QR):
            startup_usb_preview = False
        if link.mode == VisionMode.QR or (startup_usb_preview and link.mode == VisionMode.IDLE):
            try:
                scanned = scan_task(disp, link, allow_idle_preview=startup_usb_preview)
            except Exception:
                if not startup_usb_preview:
                    raise
                # Startup preview is diagnostic: transient USB/display faults
                # must not close the command channel. scan_task releases USB.
                traceback.print_exc()
                for _ in range(10):
                    link.service()
                    if app.need_exit() or link.mode not in (VisionMode.IDLE, VisionMode.QR):
                        break
                    time.sleep_ms(20)
                continue
            if link.mode not in (VisionMode.IDLE, VisionMode.QR):
                startup_usb_preview = False
            if isinstance(scanned, list):
                startup_usb_preview = False
                task = scanned
                PLACEMENT_DIGIT_ANCHOR = None
                link.send_qr_result([value for group in task for value in group])
                qr_result_waiting = True
            elif scanned is None:
                break
            elif scanned == "ring":
                run_ring_mode(disp, link)
            elif scanned == "digit":
                run_digit_mode(disp, link)
            continue
        if link.mode == VisionMode.TRACK:
            state = track_material(disp, task, link)
            if state == "qr":
                task = None
            continue
        if link.mode == VisionMode.RING:
            run_ring_mode(disp, link)
            continue
        if link.mode == VisionMode.DIGIT:
            run_digit_mode(disp, link)
            continue
        if link.mode == VisionMode.STACK:
            if task is not None:
                run_stack_mode(disp, task, link)
            else:
                link.send_chassis_position(False, 0, 0, 0, 0)
            continue
        if link.mode == VisionMode.IDLE:
            run_idle_mode(disp, link)
            continue
        time.sleep_ms(10)
finally:
    link.send_chassis_position(False,0,0,0,0)
    link.send_distance_result(False,0,0,0)
    link.close()
