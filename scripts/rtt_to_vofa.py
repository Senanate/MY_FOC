"""pyOCD RTT <-> VOFA+ 双向 TCP 原始字节透传桥（上行波形 + 下行调速指令）。"""

import select
import socket
import sys
import time

HOST = "127.0.0.1"
PORT = 9090
TARGET = "cortex_m"
RTT_ADDR = 0x20000000
RTT_SIZE = 0x5000


def _write_rtt_down(write_fn, data: bytes, timeout_s: float = 0.05) -> int:
    """向 RTT 下行通道写入数据；缓冲满时短暂重试，超时放弃以免阻塞上行波形。"""
    sent_total = 0
    deadline = time.monotonic() + timeout_s
    while sent_total < len(data):
        written = write_fn(data[sent_total:])
        if written:
            sent_total += written
        elif time.monotonic() >= deadline:
            break
        else:
            time.sleep(0.002)
    return sent_total


def forward_loop(read_fn, write_fn=None, host: str = HOST, port: int = PORT, stop_fn=None) -> None:
    """监听本地 TCP 端口，实现 MCU RTT 与 VOFA+ 之间的双向原始字节透传。"""
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((host, port))
    srv.listen(1)
    srv.setblocking(False)
    actual_port = srv.getsockname()[1]
    print(f"[RTT<->VOFA] Listening on {host}:{actual_port} (VOFA+: TCP Client + JustFloat，支持双向收发). Ctrl+C 退出。")

    client = None
    try:
        while stop_fn is None or not stop_fn():
            # 1. 非阻塞接受新的 VOFA+ 客户端连接（有新连接时替换旧连接）
            try:
                conn, addr = srv.accept()
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                conn.settimeout(0.2)  # 保证 sendall 完整发帧，同时防止对端卡死无限阻塞
                if client is not None:
                    client.close()
                client = conn
                print(f"[RTT<->VOFA] VOFA+ connected from {addr[0]}:{addr[1]}")
            except BlockingIOError:
                pass

            did_io = False

            # 2. 上行转发：MCU RTT Up -> VOFA+ TCP（JustFloat 二进制波形）
            data = read_fn()
            if data:
                did_io = True
                if client is not None:
                    try:
                        client.sendall(data)
                    except OSError:
                        print("[RTT<->VOFA] VOFA+ disconnected, waiting for reconnect...")
                        client.close()
                        client = None

            # 3. 下行转发：VOFA+ TCP -> MCU RTT Down（调速命令文本）
            if client is not None:
                try:
                    readable, _, _ = select.select([client], [], [], 0.0)
                    if readable:
                        rx = client.recv(256)
                        if not rx:
                            # 对端主动关闭连接
                            print("[RTT<->VOFA] VOFA+ disconnected, waiting for reconnect...")
                            client.close()
                            client = None
                        else:
                            did_io = True
                            if write_fn is not None:
                                sent = _write_rtt_down(write_fn, rx)
                                print(f"[VOFA->RTT] TX ({sent}/{len(rx)} B): {rx!r}")
                except OSError:
                    print("[RTT<->VOFA] VOFA+ disconnected, waiting for reconnect...")
                    client.close()
                    client = None

            if not did_io:
                time.sleep(0.002)
    finally:
        if client is not None:
            client.close()
        srv.close()


def _self_test() -> None:
    """无硬件自检：在本地回环 TCP 上验证上行 JustFloat 与下行命令双向透传。"""
    import threading

    payload = b"\x00\x00\x80\x3f" * 5 + b"\x00\x00\x80\x7f"
    cmd = b"15.5\n"
    up_queue = []
    down_received = bytearray()
    stop = threading.Event()

    def fake_read() -> bytes:
        return up_queue.pop(0) if up_queue else b""

    def fake_write(data: bytes) -> int:
        down_received.extend(data)
        return len(data)

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.bind((HOST, 0))
    free_port = srv.getsockname()[1]
    srv.close()

    t = threading.Thread(
        target=forward_loop,
        args=(fake_read, fake_write, HOST, free_port, stop.is_set),
        daemon=True,
    )
    t.start()
    time.sleep(0.05)

    with socket.create_connection((HOST, free_port), timeout=2.0) as cli:
        # 验证上行：RTT -> TCP
        up_queue.append(payload)
        got = cli.recv(64)
        assert got == payload, f"up mismatch: {got!r}"

        # 验证下行：TCP -> RTT
        cli.sendall(cmd)
        deadline = time.monotonic() + 1.0
        while bytes(down_received) != cmd and time.monotonic() < deadline:
            time.sleep(0.01)
        assert bytes(down_received) == cmd, f"down mismatch: {bytes(down_received)!r}"

    stop.set()
    t.join(timeout=2.0)
    print("SELF-TEST PASSED")


def main() -> None:
    if "--self-test" in sys.argv:
        _self_test()
        return

    from pyocd.core.helpers import ConnectHelper
    from pyocd.debug.rtt import RTTControlBlock

    port = int(sys.argv[1]) if len(sys.argv) > 1 else PORT
    session = ConnectHelper.session_with_chosen_probe(
        target_override=TARGET,
        connect_mode="attach",
        blocking=False,
        return_first=True,
        auto_open=True,
    )
    if session is None:
        sys.exit("未检测到 CMSIS-DAP，请检查接线或先关闭 Keil Debug / rtt_viewer.py。")

    try:
        with session:
            target = session.board.target
            cb = RTTControlBlock.from_target(target, address=RTT_ADDR, size=RTT_SIZE)
            cb.start()
            if not cb.up_channels:
                sys.exit("未找到 RTT 上行通道。")
            up = cb.up_channels[0]
            down = cb.down_channels[0] if cb.down_channels else None
            if down is None:
                print("[RTT<->VOFA] 警告：未找到 RTT 下行通道，仅启用上行波形转发。")
            target.resume()
            up.read()  # 丢弃上电积压数据，保证 VOFA+ 从最新波形帧开始显示
            forward_loop(up.read, down.write if down is not None else None, HOST, port)
    except KeyboardInterrupt:
        print("\n[RTT<->VOFA] Stopped, CMSIS-DAP released.")


if __name__ == "__main__":
    main()
