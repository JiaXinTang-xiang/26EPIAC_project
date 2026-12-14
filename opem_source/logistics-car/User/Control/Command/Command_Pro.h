#ifndef _COMMAND_PRO_H_
#define _COMMAND_PRO_H_

#include "stm32h7xx_hal.h"
#include <stdbool.h>
#include <stdint.h>

#include "Command_control.h"
#include "Arm_control.h"
#include "Steer_control.h"
#include "dm_motor.h"

typedef enum
{
  COMMAND_PRO_RESULT_IDLE = 0U,
  COMMAND_PRO_RESULT_ACTIVE,
  COMMAND_PRO_RESULT_SUCCEEDED,
  COMMAND_PRO_RESULT_FAILED,
  COMMAND_PRO_RESULT_CANCELED
} Command_Pro_Result_t;

/* 楂樼骇鍔ㄤ綔鎺у埗鍒濆鍖栥€?*/
void Command_Pro_Init(void);

/* 鍦ㄤ富寰幆涓皟鐢ㄤ竴娆★紝鎺ㄨ繘褰撳墠楂樼骇鍔ㄤ綔鐨勪笅涓€姝ャ€?*/
void Command_Pro_Process(void);

/* 杩斿洖褰撳墠鏄惁鏈夐珮绾у姩浣滄鍦ㄦ墽琛屻€?*/
bool Command_Pro_Is_Busy(void);

/* 璇诲彇鏈€杩戜竴娆?P1/P2/P3 缁勫悎澶瑰彇鍔ㄤ綔鐨勭粨鏋溿€?*/
Command_Pro_Result_t Command_Pro_Get_Result(void);

/* 绔嬪嵆缁堟楂樼骇鍔ㄤ綔鐘舵€佹満锛岄樆姝㈠悗缁満姊版楠ょ户缁笅鍙戙€?*/
bool Command_Pro_Cancel(void);

/* 鍚姩鈥滄姄鍙栤€濆姩浣滐細寮€澶圭埅銆佷笅闄嶃€侀棴澶圭埅銆佷笂鍗囥€?*/
bool Command_Claw_g(void);

/* 鍚姩 Claw,p 鍔ㄤ綔锛氫娇鐢ㄨ嚜宸辩殑涓嬮檷楂樺害鍜岀瓑寰呭弬鏁般€?*/
bool Command_Claw_p(void);

/* 鍚姩 pp,1 鏀剧疆鍔ㄤ綔銆?*/
bool Command_Pp_1(void);

/* 鍚姩 pp,2 鏀剧疆鍔ㄤ綔銆?*/
bool Command_Pp_2(void);

/* 鍚姩 pp,3 鏀剧疆鍔ㄤ綔銆?*/
bool Command_Pp_3(void);

/* 鍚姩 gp,1 鍙栫墿鍔ㄤ綔銆?*/
bool Command_Gp_1(void);

/* 鍚姩 gp,2 鍙栫墿鍔ㄤ綔銆?*/
bool Command_Gp_2(void);

/* 鍚姩 gp,3 鍙栫墿鍔ㄤ綔銆?*/
bool Command_Gp_3(void);

/* 妲?1 鍙栫墿鍙婂浣嶅悗杩藉姞 g 楂樺害鏀剧疆銆佸洖鍗囷紱鍙傛暟瑙?action_config.h銆?*/
bool Command_Gp_1_G(void);

/* 妲?1 鍙栫墿鍙婂浣嶅悗杩藉姞 m 楂樺害鏀剧疆銆佸洖鍗囷紱鍚屾牱鍖呭惈寮犵埅閲婃斁銆?*/
bool Command_Gp_1_M(void);

/* 妲?2 鍙栫墿鍙婂浣嶅悗杩藉姞 g 楂樺害鏀剧疆銆佸洖鍗囷紱鍙傛暟瑙?action_config.h銆?*/
bool Command_Gp_2_G(void);

/* 妲?2 鍙栫墿鍙婂浣嶅悗杩藉姞 m 楂樺害鏀剧疆銆佸洖鍗囷紱鍚屾牱鍖呭惈寮犵埅閲婃斁銆?*/
bool Command_Gp_2_M(void);

/* 妲?3 鍙栫墿鍙婂浣嶅悗杩藉姞 g 楂樺害鏀剧疆銆佸洖鍗囷紱鍙傛暟瑙?action_config.h銆?*/
bool Command_Gp_3_G(void);

/* 妲?3 鍙栫墿鍙婂浣嶅悗杩藉姞 m 楂樺害鏀剧疆銆佸洖鍗囷紱鍚屾牱鍖呭惈寮犵埅閲婃斁銆?*/
bool Command_Gp_3_M(void);

/* 鍚姩 Ring1,g 鍛戒护锛氬厛鎵ц gp1 鍙栫墿锛屽啀鎸?Ring1 濮挎€佸湪 g 楂樺害閲婃斁銆?*/
bool Command_Ring_1_G(void);
/* 鍚姩 Ring1,m 鍛戒护锛氬厛鎵ц gp1 鍙栫墿锛屽啀鎸?Ring1 濮挎€佸湪 m 楂樺害閲婃斁銆?*/
bool Command_Ring_1_M(void);
/* 鍚姩 Ring2,g 鍛戒护锛氬厛鎵ц gp2 鍙栫墿锛屽啀鎸?Ring2 濮挎€佸湪 g 楂樺害閲婃斁銆?*/
bool Command_Ring_2_G(void);
/* 鍚姩 Ring2,m 鍛戒护锛氬厛鎵ц gp2 鍙栫墿锛屽啀鎸?Ring2 濮挎€佸湪 m 楂樺害閲婃斁銆?*/
bool Command_Ring_2_M(void);
/* 鍚姩 Ring3,g 鍛戒护锛氬厛鎵ц gp3 鍙栫墿锛屽啀鎸?Ring3 濮挎€佸湪 g 楂樺害閲婃斁銆?*/
bool Command_Ring_3_G(void);
/* 鍚姩 Ring3,m 鍛戒护锛氬厛鎵ц gp3 鍙栫墿锛屽啀鎸?Ring3 濮挎€佸湪 m 楂樺害閲婃斁銆?*/
bool Command_Ring_3_M(void);

/* 鐙珛缁勫悎娴嬭瘯锛歳t,婧愯浆鐩樹綅,鐩爣鍦嗙幆浣嶏紱rg,婧愬渾鐜綅,鐩爣杞洏浣嶃€?*/
bool Command_Rt(uint8_t source_slot, uint8_t target_ring);
/* Final storage RT/RT_M: after safe lift/retraction, start the background
 * travel DM/turntable posture and finish without waiting for rotation. */
bool Command_Pro_Set_Travel_Handoff(float travel_dm_target);
/* Queue the next source position while the current RT/RG transfer is still
 * active.  The DM ramp starts only after the current arm has lifted safely
 * and retracted to zero. */
bool Command_Pro_Queue_Next_Source(bool turntable_source, uint8_t source_index);
/* 设置 RT/RT_M 从自身转盘夹取后返回的升降安全高度；空闲时用于当前动作，
 * 搬运进行中用于下一次已排队动作。 */
bool Command_Pro_Set_Transfer_Source_Lift_Safe_Position(uint32_t position);
/* M variant of rt: turntable source slot to ring target, releasing at 27000. */
bool Command_Rt_M(uint8_t source_slot, uint8_t target_ring);
bool Command_Rg(uint8_t source_ring, uint8_t target_slot);
/* 鍖哄煙鏈€鍚庝竴娆″洖鏀讹細鍗囬檷銆佷几缂╁畨鍏ㄦ敹灏惧悗鐩存帴璁捐椹剁洰鏍囷紝涓嶅洖0锛?
 * 鎴愬姛浠呰〃绀哄彲绂诲紑锛岃揪濡欑户缁敱 MotorService 鍚庡彴鏂滃潯鎵ц銆?*/
bool Command_Rg_Final(uint8_t source_ring, uint8_t target_slot, float travel_dm_target);

/* 鍚姩 gr,1 鍛戒护锛氭寜 Ring1 濮挎€佷粠鍦伴潰澶瑰彇鐗╂枡锛屽啀鎵ц pp,1 鏀惧洖鑷韩銆?*/
bool Command_Gr_1(void);
/* 鍚姩 gr,2 鍛戒护锛氭寜 Ring2 濮挎€佷粠鍦伴潰澶瑰彇鐗╂枡锛屽啀鎵ц pp,2 鏀惧洖鑷韩銆?*/
bool Command_Gr_2(void);
/* 鍚姩 gr,3 鍛戒护锛氭寜 Ring3 濮挎€佷粠鍦伴潰澶瑰彇鐗╂枡锛屽啀鎵ц pp,3 鏀惧洖鑷韩銆?*/
bool Command_Gr_3(void);

/* 鍚姩 p1 缁勫悎鍔ㄤ綔锛氬厛鎵ц Claw,p锛屽啀鎵ц pp,1銆?*/
bool Command_P1(void);

/* 鍚姩 p2 缁勫悎鍔ㄤ綔锛氬厛鎵ц Claw,p锛屽啀鎵ц pp,2銆?*/
bool Command_P2(void);

/* 鍚姩 p3 缁勫悎鍔ㄤ綔锛氬厛鎵ц Claw,p锛屽啀鎵ц pp,3銆?*/
bool Command_P3(void);
/* 鍖哄煙鏈€鍚庝竴娆″師鏂欐姄鍙栵細pp,3瀹夊叏鏀跺熬鍚庣洿鎺ヨ琛岄┒鐩爣锛屼笉鍥?銆?*/
bool Command_P3_Final(float travel_dm_target);
/* 鏈欢婧愬す鐖棴鍚堝苟绋冲畾锛涗粎鎺堟潈鍘熸枡鍖哄苟琛岀鍦恒€?*/
bool Command_Pro_Final_Pick_Complete(void);
/* 浠呰〃绀烘渶鍚庝竴娆℃斁鏂欏凡缁撴潫寮犵埅绛夊緟锛屽彲浠ュ苟琛岀粨鏉熸憚鍍忓ご鎵规锛?
 * 涓嶈兘鎹鍚姩搴曠洏锛屼粛闇€绛夐珮绾у姩浣滄垚鍔燂紙鍗囬檷銆佷几缂╁畨鍏ㄦ敹灏撅級銆?*/
bool Command_Pro_Final_Release_Complete(void);

/* 鍚姩 g1 缁勫悎鍔ㄤ綔锛氬厛鎵ц Claw,g锛屽啀鎵ц pp,1銆?*/
bool Command_G1(void);

/* 鍚姩 g2 缁勫悎鍔ㄤ綔锛氬厛鎵ц Claw,g锛屽啀鎵ц pp,2銆?*/
bool Command_G2(void);

/* 鍚姩 g3 缁勫悎鍔ㄤ綔锛氬厛鎵ц Claw,g锛屽啀鎵ц pp,3銆?*/
bool Command_G3(void);

bool Command_End(void);

#endif
