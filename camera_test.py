import json
import socket
import threading
import time
import urllib.request
import numpy as np
import cv2

ESP32_IP = "192.168.0.106"
PORT = 80
WIDTH = 160
HEIGHT = 120
FRAME_SIZE = WIDTH * HEIGHT * 2
WINDOW_NAME = "AI Cap - Live Camera"

# Shared state between receiver thread and UI thread (no frame queue = zero backlog)
state_lock = threading.Lock()
latest_raw = None
latest_id = 0
latest_rx_ms = 0.0
actual_fps = 0.0
conn_status = "Connecting..."
reconnect_count = 0
esp_info = {}
running = True


def fetch_status():
    """Fetch ESP32 diagnostics once before opening /raw (single-client server)."""
    try:
        with urllib.request.urlopen(f"http://{ESP32_IP}:{PORT}/status", timeout=2) as r:
            return json.loads(r.read().decode())
    except Exception:
        return {}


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


def connect_raw_stream(query=""):
    sock = socket.create_connection((ESP32_IP, PORT), timeout=10)
    sock.settimeout(10)
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 65536)
    path = f"/raw{query}"
    sock.sendall(
        f"GET {path} HTTP/1.1\r\nHost: esp32\r\nConnection: close\r\n\r\n".encode()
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

    return sock


def receiver_loop():
    global latest_raw, latest_id, latest_rx_ms, actual_fps, conn_status, reconnect_count, esp_info

    while running:
        sock = None
        try:
            with state_lock:
                conn_status = "Connecting..."
            info = fetch_status()
            sock = connect_raw_stream()
            with state_lock:
                esp_info = info
                conn_status = "Connected"

            count = 0
            fps_t0 = time.perf_counter()

            while running:
                ft0 = time.perf_counter()
                raw = receive_exact(sock, FRAME_SIZE)
                rx_ms = (time.perf_counter() - ft0) * 1000.0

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
                    latest_rx_ms = rx_ms
                    if new_fps is not None:
                        actual_fps = new_fps

        except Exception as e:
            if running:
                with state_lock:
                    conn_status = f"Reconnecting ({type(e).__name__})"
                    reconnect_count += 1
                time.sleep(1.5)
        finally:
            if sock:
                try:
                    sock.close()
                except OSError:
                    pass


def gray_world_wb(image):
    avg = image.mean(axis=(0, 1))
    scale = np.clip(avg.mean() / np.maximum(avg, 1.0), 0.7, 1.4)
    return np.clip(image.astype(np.float32) * scale, 0, 255).astype(np.uint8)


def process_frame(raw, swap_bytes=0, swap_rb=0, denoise=12, sharpness=0.4, auto_wb=0, scale=4, fast_mode=0):
    # I2SCamera packs little-endian RGB565; COLOR_BGR5652BGR produces OpenCV BGR directly
    data = np.frombuffer(raw, dtype=np.uint8).reshape(HEIGHT, WIDTH, 2)
    if swap_bytes:
        data = np.ascontiguousarray(data[:, :, ::-1])

    code = cv2.COLOR_BGR5652RGB if swap_rb else cv2.COLOR_BGR5652BGR
    native_bgr = cv2.cvtColor(data, code)

    # Edge-contrast metric (Laplacian variance on native 160x120; not a physical lens encoder)
    gray = cv2.cvtColor(native_bgr, cv2.COLOR_BGR2GRAY)
    edge_metric = float(cv2.Laplacian(gray, cv2.CV_64F).var())

    if fast_mode:
        # Bypass bilateral denoise and Lanczos4 upscaling (ready for low-overhead YOLO inference)
        return native_bgr, native_bgr, edge_metric

    img = native_bgr
    if auto_wb:
        img = gray_world_wb(img)

    # Optional YCrCb denoising: smooths chroma speckles while keeping luma edges intact
    if denoise > 0:
        ycrcb = cv2.cvtColor(img, cv2.COLOR_BGR2YCrCb)
        y, cr, cb = cv2.split(ycrcb)
        cr = cv2.GaussianBlur(cr, (5, 5), 1.2)
        cb = cv2.GaussianBlur(cb, (5, 5), 1.2)
        y = cv2.bilateralFilter(y, d=5, sigmaColor=denoise, sigmaSpace=denoise)
        img = cv2.cvtColor(cv2.merge([y, cr, cb]), cv2.COLOR_YCrCb2BGR)

    scale = max(1, min(4, int(scale)))
    out_w, out_h = WIDTH * scale, HEIGHT * scale

    if scale > 1:
        if scale >= 3:
            img = cv2.resize(img, (WIDTH * 2, HEIGHT * 2), interpolation=cv2.INTER_LANCZOS4)
        if sharpness > 0:
            blurred = cv2.GaussianBlur(img, (0, 0), 0.9)
            img = cv2.addWeighted(img, 1.0 + sharpness, blurred, -sharpness, 0)
        if img.shape[1] != out_w or img.shape[0] != out_h:
            img = cv2.resize(img, (out_w, out_h), interpolation=cv2.INTER_LANCZOS4)
    elif sharpness > 0:
        blurred = cv2.GaussianBlur(img, (0, 0), 0.8)
        img = cv2.addWeighted(img, 1.0 + sharpness, blurred, -sharpness, 0)

    return img, native_bgr, edge_metric


def main():
    global running

    rx_thread = threading.Thread(target=receiver_loop, daemon=True)
    rx_thread.start()

    cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WINDOW_NAME, 640, 480)

    cv2.createTrackbar("Fast/YOLO", WINDOW_NAME, 0, 1, lambda x: None)
    cv2.createTrackbar("Swap Bytes", WINDOW_NAME, 0, 1, lambda x: None)
    cv2.createTrackbar("Swap R/B", WINDOW_NAME, 0, 1, lambda x: None)
    cv2.createTrackbar("Denoise", WINDOW_NAME, 12, 40, lambda x: None)
    cv2.createTrackbar("Sharpness", WINDOW_NAME, 4, 15, lambda x: None)
    cv2.createTrackbar("Auto WB", WINDOW_NAME, 0, 1, lambda x: None)
    cv2.createTrackbar("Scale (1-4x)", WINDOW_NAME, 4, 4, lambda x: None)

    print(f"Starting AI Cap receiver for {ESP32_IP}:{PORT}/raw ...")
    print("Controls: S = Save snapshot (native + display) | Q = Quit")

    last_rendered_id = -1
    last_display = None
    last_native = None

    try:
        while True:
            with state_lock:
                raw = latest_raw
                fid = latest_id
                rx_ms = latest_rx_ms
                fps = actual_fps
                status = conn_status
                reconn = reconnect_count
                info = esp_info

            if raw is not None and (fid != last_rendered_id or last_display is None):
                fast_mode = cv2.getTrackbarPos("Fast/YOLO", WINDOW_NAME)
                swap_bytes = cv2.getTrackbarPos("Swap Bytes", WINDOW_NAME)
                swap_rb = cv2.getTrackbarPos("Swap R/B", WINDOW_NAME)
                denoise = cv2.getTrackbarPos("Denoise", WINDOW_NAME)
                sharpness = cv2.getTrackbarPos("Sharpness", WINDOW_NAME) / 10.0
                auto_wb = cv2.getTrackbarPos("Auto WB", WINDOW_NAME)
                scale = max(1, cv2.getTrackbarPos("Scale (1-4x)", WINDOW_NAME))

                display, native_bgr, edge_metric = process_frame(
                    raw, swap_bytes, swap_rb, denoise, sharpness, auto_wb, scale, fast_mode
                )

                hud = display
                if hud.shape[1] < 480:
                    hud = cv2.resize(hud, (640, 480), interpolation=cv2.INTER_NEAREST)

                rssi_str = f"RSSI:{info['rssi']}" if "rssi" in info else "RSSI:?"
                pid_str = f"PID:{info['pid']}" if "pid" in info else ""
                color = (0, 255, 0) if status == "Connected" else (0, 165, 255)
                cv2.putText(
                    hud,
                    f"{status} | {fps:.2f} FPS | rx:{rx_ms:.0f}ms | {rssi_str} | reconn:{reconn}",
                    (12, 26),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.54,
                    color,
                    2,
                )
                cv2.putText(
                    hud,
                    f"160x120 RGB565 -> {display.shape[1]}x{display.shape[0]} | Edge:{edge_metric:.0f} {pid_str}",
                    (12, 50),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.46,
                    (255, 255, 255),
                    1,
                )

                last_display = hud
                last_native = native_bgr
                last_rendered_id = fid
                cv2.imshow(WINDOW_NAME, last_display)
            elif raw is None:
                blank = np.zeros((480, 640, 3), dtype=np.uint8)
                cv2.putText(blank, f"AI Cap | {status} ({ESP32_IP}:{PORT})", (20, 240),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
                cv2.imshow(WINDOW_NAME, blank)

            key = cv2.waitKey(15) & 0xFF
            if key == ord("q"):
                break
            elif key == ord("s") and last_display is not None and last_native is not None:
                ts = time.strftime("%Y%m%d_%H%M%S")
                cv2.imwrite(f"snap_native_{ts}.png", last_native)
                cv2.imwrite(f"snap_display_{ts}.png", last_display)
                print(f"Saved snap_native_{ts}.png and snap_display_{ts}.png")

    finally:
        running = False
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
