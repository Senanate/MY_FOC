"""Minimal pyOCD RTT -> TCP raw-byte bridge for VOFA+ (JustFloat / FireWater / RawData)."""

import socket
import sys
import time

HOST = "127.0.0.1"
PORT = 9090
TARGET = "cortex_m"
RTT_ADDR = 0x20000000
RTT_SIZE = 0x5000


def forward_loop(read_fn, host: str = HOST, port: int = PORT, stop_fn=None) -> None:
    """Accept VOFA+ TCP clients and forward raw RTT bytes without buffering or parsing."""
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((host, port))
    srv.listen(1)
    srv.setblocking(False)
    actual_port = srv.getsockname()[1]
    print(f"[RTT->VOFA] Listening on {host}:{actual_port} (VOFA+: TCP Client + JustFloat). Ctrl+C to quit.")

    client = None
    try:
        while stop_fn is None or not stop_fn():
            try:
                conn, addr = srv.accept()
                conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                if client is not None:
                    client.close()
                client = conn
                print(f"[RTT->VOFA] VOFA+ connected from {addr[0]}:{addr[1]}")
            except BlockingIOError:
                pass

            data = read_fn()
            if data:
                if client is not None:
                    try:
                        client.sendall(data)
                    except OSError:
                        print("[RTT->VOFA] VOFA+ disconnected, waiting for reconnect...")
                        client.close()
                        client = None
            else:
                time.sleep(0.002)
    finally:
        if client is not None:
            client.close()
        srv.close()


def _self_test() -> None:
    """Verify raw JustFloat byte forwarding over loopback TCP without hardware."""
    import threading

    payload = b"\x00\x00\x80\x3f" * 5 + b"\x00\x00\x80\x7f"
    queue = []
    stop = threading.Event()

    def fake_read() -> bytes:
        return queue.pop(0) if queue else b""

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.bind((HOST, 0))
    free_port = srv.getsockname()[1]
    srv.close()

    t = threading.Thread(target=forward_loop, args=(fake_read, HOST, free_port, stop.is_set), daemon=True)
    t.start()
    time.sleep(0.05)

    with socket.create_connection((HOST, free_port), timeout=2.0) as cli:
        queue.append(payload)
        got = cli.recv(64)
        assert got == payload, f"mismatch: {got!r}"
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
            target.resume()
            up.read()  # Discard stale boot backlog so VOFA+ starts with fresh frames.
            forward_loop(up.read, HOST, port)
    except KeyboardInterrupt:
        print("\n[RTT->VOFA] Stopped, CMSIS-DAP released.")


if __name__ == "__main__":
    main()
