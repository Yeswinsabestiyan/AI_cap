import concurrent.futures
import json
import socket
import threading
import time
import urllib.request
import numpy as np
import cv2

ESP32_IP = "192.168.0.101"
PORT = 80
WIDTH = 160
HEIGHT = 120
DEFAULT_FRAME_SIZE = WIDTH * HEIGHT * 2
WINDOW_NAME = "AI Cap - Live Camera"

# Set True when integrating YOLO so heavy display filters default to OFF
YOLO_MODE = False

state_lock = threading.Lock()
latest_raw = None
latest_id = 0
latest_mode = "RGB565"
latest_frame_bytes = DEFAULT_FRAME_SIZE
receive_fps = 0.0
conn_status = "Connecting..."
running = True


def parse_http_headers(header_bytes):
    headers = {}
    lines = header_bytes.decode(errors="replace").split("\r\n")
    for line in lines[1:]:
        if ":" in line:
            k, v = line.split(":", 1)
            headers[k.strip().lower()] = v.strip()
    return headers


def receive_exact(sock, size):
    buf = bytearray(size)
    view = memoryview(buf)
    got = 0
    while got < size:
        n = sock.recv_into(view[got:], size - got)
        if n == 0:
            raise ConnectionError("ESP32 disconnected")
        got += n
    return bytes(buf)


def discover_esp32_ip():
    """Find the ESP32 on the local /24 subnet if its DHCP IP changed."""
    try:
        local_ip = socket.gethostbyname(socket.gethostname())
        prefix = ".".join(local_ip.split(".")[:3])
    except Exception:
        prefix = "192.168.0"

    def probe(ip):
        try:
            with urllib.request.urlopen(f"http://{ip}:{PORT}/status", timeout=0.6) as r:
                data = json.loads(r.read().decode())
                if "xres" in data and "yres" in data:
                    return ip
        except Exception:
            pass
        return None

    candidates = [f"{prefix}.{i}" for i in range(100, 140)]
    with concurrent.futures.ThreadPoolExecutor(max_workers=20) as ex:
        for res in ex.map(probe, candidates):
            if res:
                return res
    return None


def connect_raw_stream():
    global ESP32_IP
    try:
        sock = socket.create_connection((ESP32_IP, PORT), timeout=4)
    except OSError:
        found = discover_esp32_ip()
        if found:
            print(f"Found ESP32 at new DHCP IP: {found}")
            ESP32_IP = found
            sock = socket.create_connection((ESP32_IP, PORT), timeout=4)
        else:
            raise
    sock.settimeout(10)
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 65536)
    sock.sendall(
        b"GET /raw HTTP/1.1\r\n"
        b"Host: esp32\r\n"
        b"Connection: close\r\n\r\n"
    )

    header = bytearray()
    while b"\r\n\r\n" not in header:
        chunk = sock.recv(1)
        if not chunk:
            raise ConnectionError("No HTTP response")
        header.extend(chunk)
        if len(header) > 4096:
            raise ConnectionError("HTTP header too large")

    if b"200 OK" not in header:
        raise ConnectionError("ESP32 returned an HTTP error")

    hdrs = parse_http_headers(header)
    mode = hdrs.get("x-mode", "RGB565").upper()
    frame_bytes = int(hdrs.get("x-frame-bytes", DEFAULT_FRAME_SIZE))
    return sock, mode, frame_bytes


def receiver_loop():
    global latest_raw, latest_id, latest_mode, latest_frame_bytes, receive_fps, conn_status

    while running:
        sock = None
        try:
            with state_lock:
                conn_status = "Connecting..."
            sock, mode, frame_bytes = connect_raw_stream()
            with state_lock:
                latest_mode = mode
                latest_frame_bytes = frame_bytes
                conn_status = "Connected"

            count = 0
            fps_t0 = time.perf_counter()

            while running:
                raw = receive_exact(sock, frame_bytes)

                count += 1
                elapsed = time.perf_counter() - fps_t0
                new_fps = None
                if elapsed >= 2.0:
                    new_fps = count / elapsed
                    count = 0
                    fps_t0 = time.perf_counter()

                with state_lock:
                    latest_raw = raw
                    latest_id += 1
                    if new_fps is not None:
                        receive_fps = new_fps

        except Exception as e:
            if running:
                with state_lock:
                    conn_status = f"Reconnecting ({type(e).__name__})"
                time.sleep(1.5)
        finally:
            if sock:
                try:
                    sock.close()
                except OSError:
                    pass


def convert_frame(raw, mode, swap_bytes=0, swap_rb=0):
    if mode == "RGB332":
        arr = np.frombuffer(raw, dtype=np.uint8).reshape(HEIGHT, WIDTH)
        r = ((arr >> 5) & 0x07) * 255 // 7
        g = ((arr >> 2) & 0x07) * 255 // 7
        b = (arr & 0x03) * 255 // 3
        return np.stack([b, g, r], axis=-1).astype(np.uint8)

    if mode == "GRAY8":
        gray = np.frombuffer(raw, dtype=np.uint8).reshape(HEIGHT, WIDTH)
        return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

    # Default: RGB565 (little-endian [low, high] -> OpenCV BGR5652BGR)
    data = np.frombuffer(raw, dtype=np.uint8).reshape(HEIGHT, WIDTH, 2)
    if swap_bytes:
        data = np.ascontiguousarray(data[:, :, ::-1])
    code = cv2.COLOR_BGR5652RGB if swap_rb else cv2.COLOR_BGR5652BGR
    return cv2.cvtColor(data, code)


def run_yolo(frame):
    """Placeholder for future YOLO inference on converted BGR frame."""
    # TODO: Implement YOLO detection here
    return frame


def apply_heavy_filters(image, denoise=12, sharpness=0.4):
    """Optional heavy filters (bilateral, Lanczos4 x2, sharpen); toggle with F."""
    if denoise > 0:
        ycrcb = cv2.cvtColor(image, cv2.COLOR_BGR2YCrCb)
        y, cr, cb = cv2.split(ycrcb)
        cr = cv2.GaussianBlur(cr, (5, 5), 1.2)
        cb = cv2.GaussianBlur(cb, (5, 5), 1.2)
        y = cv2.bilateralFilter(y, d=5, sigmaColor=denoise, sigmaSpace=denoise)
        image = cv2.cvtColor(cv2.merge([y, cr, cb]), cv2.COLOR_YCrCb2BGR)

    # Lanczos4 x2 -> sharpen -> Lanczos4 to 640x480
    mid = cv2.resize(image, (WIDTH * 2, HEIGHT * 2), interpolation=cv2.INTER_LANCZOS4)
    if sharpness > 0:
        blurred = cv2.GaussianBlur(mid, (0, 0), 0.9)
        mid = cv2.addWeighted(mid, 1.0 + sharpness, blurred, -sharpness, 0)
    return cv2.resize(mid, (640, 480), interpolation=cv2.INTER_LANCZOS4)


def main():
    global running

    filters_enabled = not YOLO_MODE

    rx_thread = threading.Thread(target=receiver_loop, daemon=True)
    rx_thread.start()

    cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WINDOW_NAME, 640, 480)

    cv2.createTrackbar("Swap Bytes", WINDOW_NAME, 0, 1, lambda x: None)
    cv2.createTrackbar("Swap Colours", WINDOW_NAME, 0, 1, lambda x: None)
    cv2.createTrackbar("Denoise", WINDOW_NAME, 12, 40, lambda x: None)
    cv2.createTrackbar("Sharpness", WINDOW_NAME, 4, 15, lambda x: None)

    print(f"AI Cap viewer started ({ESP32_IP}:{PORT}/raw)")
    print("Controls: F = Toggle heavy filters | S = Snapshot | Q = Quit")

    last_rendered_id = -1
    last_display = None
    disp_count = 0
    disp_t0 = time.perf_counter()
    display_fps = 0.0

    try:
        while True:
            with state_lock:
                raw = latest_raw
                fid = latest_id
                mode = latest_mode
                fbytes = latest_frame_bytes
                rx_fps = receive_fps
                status = conn_status

            if raw is not None and (fid != last_rendered_id or last_display is None):
                swap_bytes = cv2.getTrackbarPos("Swap Bytes", WINDOW_NAME)
                swap_rb = cv2.getTrackbarPos("Swap Colours", WINDOW_NAME)
                denoise = cv2.getTrackbarPos("Denoise", WINDOW_NAME)
                sharpness = cv2.getTrackbarPos("Sharpness", WINDOW_NAME) / 10.0

                frame = convert_frame(raw, mode, swap_bytes, swap_rb)
                frame = run_yolo(frame)

                if filters_enabled:
                    display = apply_heavy_filters(frame, denoise, sharpness)
                else:
                    display = cv2.resize(frame, (640, 480), interpolation=cv2.INTER_NEAREST)

                disp_count += 1
                dt = time.perf_counter() - disp_t0
                if dt >= 2.0:
                    display_fps = disp_count / dt
                    disp_count = 0
                    disp_t0 = time.perf_counter()

                color = (0, 255, 0) if status == "Connected" else (0, 165, 255)
                cv2.putText(
                    display,
                    f"{status} | Receive FPS: {rx_fps:.2f} | Display FPS: {display_fps:.2f}",
                    (12, 26),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    color,
                    2,
                )
                cv2.putText(
                    display,
                    f"Mode: {mode} ({fbytes} B) | Filters(F): {'ON' if filters_enabled else 'OFF'}",
                    (12, 50),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.48,
                    (255, 255, 255),
                    1,
                )

                last_display = display
                last_rendered_id = fid
                cv2.imshow(WINDOW_NAME, last_display)
            elif raw is None:
                blank = np.zeros((480, 640, 3), dtype=np.uint8)
                cv2.putText(blank, f"AI Cap | {status}", (20, 240),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
                cv2.imshow(WINDOW_NAME, blank)

            key = cv2.waitKey(15) & 0xFF
            if key == ord("q"):
                break
            elif key == ord("f"):
                filters_enabled = not filters_enabled
                last_rendered_id = -1  # Force immediate re-render
                print(f"Heavy filters: {'ON' if filters_enabled else 'OFF'}")
            elif key == ord("s") and last_display is not None:
                fname = time.strftime("snap_%Y%m%d_%H%M%S.png")
                cv2.imwrite(fname, last_display)
                print(f"Saved {fname}")

    finally:
        running = False
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
