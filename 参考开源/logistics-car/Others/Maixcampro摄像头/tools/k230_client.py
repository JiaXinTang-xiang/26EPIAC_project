"""K230 网络视觉服务的主机端客户端（在 PC 上运行）。

用法：
    python k230_client.py <K230的IP> [端口]

    默认端口 8888，IP 在 K230 连上 WiFi 后终端会打印（或板子端
    net_vision_server.py 启动信息里）。

连接后：
  - 终端实时打印 K230 回传的检测结果 JSON：
      {"color":"BLACK","n":1,"w":120,"h":180,"a":0.667,"cx":320,"cy":240,...}
  - 在 > 提示符输入命令发给 K230：
      servo 45        舵机缓动到 45 度
      fmt             列出 USB 图像格式
      fmt 1           切换格式
      status          立即要一条最新结果（并恢复持续回传）
      stop            暂停持续回传
      put <本地文件> <远程名>   上传文件到 K230 的 /sdcard/
      run <远程名>     让 K230 执行刚上传的文件（新程序接管）
      quit            退出
"""
import socket
import sys
import threading


def main():
    host = sys.argv[1] if len(sys.argv) > 1 else "192.168.1.100"
    port = int(sys.argv[2]) if len(sys.argv) > 2 else 8888

    sock = socket.create_connection((host, port), timeout=5)
    print("已连接 %s:%d" % (host, port))

    def recv_loop():
        buf = b""
        while True:
            try:
                data = sock.recv(4096)
            except OSError:
                break
            if not data:
                print("\n[连接已断开]")
                break
            buf += data
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                print(line.decode("utf-8", "ignore"))

    threading.Thread(target=recv_loop, daemon=True).start()

    print("命令: servo N | fmt [N] | status | stop | "
          "put <本地> <远程> | run <远程> | quit")

    while True:
        try:
            cmd = input("> ").strip()
        except (EOFError, KeyboardInterrupt):
            break
        if not cmd:
            continue
        if cmd.lower() == "quit":
            break
        if cmd.startswith("put "):
            try:
                _, local, remote = cmd.split(maxsplit=2)
                with open(local, "rb") as stream:
                    data = stream.read()
                sock.sendall(("PUT %s %d\n" % (remote, len(data))).encode())
                sock.sendall(data)
                print("已发送 %s -> %s（%d 字节）" % (local, remote,
                                                      len(data)))
            except (OSError, ValueError) as exc:
                print("上传失败: %s（用法: put 本地文件 远程名）" % exc)
            continue
        sock.sendall((cmd + "\n").encode())

    sock.close()
    print("已退出")


if __name__ == "__main__":
    main()
