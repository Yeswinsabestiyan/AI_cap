import socket
import threading
import time
import numpy as np
import cv2

ESP32_IP = "192.168.0.106"
PORT = 80

WIDTH = 160
HEIGHT = 120
FRAME_SIZE = WIDTH * HEIGHT * 2
WINDOW_NAME = "AI CAP - LIVE CAMERA"

latest = None
latest_id = 0
lock = threading.Lock()
running = True
receive_fps = 0.0
connected = False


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


def receiver():
    global latest, latest_id, receive_fps, connected

    while running:
        sock = None
        try:
            print("Connecting to AI Cap...")
            sock = socket.create_connection((ESP32_IP, PORT), timeout=10)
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

            connected = True
            print("AI Cap connected!")

            count = 0
            start = time.time()

            while running:
                raw = receive_exact(sock, FRAME_SIZE)

                with lock:
                    latest = raw
                    latest_id += 1

                count += 1
                elapsed = time.time() - start
                if elapsed >= 2.0:
                    with lock:
                        receive_fps = count / elapsed
                    count = 0
                    start = time.time()

        except Exception as e:
            connected = False
            if running:
                print("Connection error:", e)
                time.sleep(1.5)
        finally:
            connected = False
            if sock:
                try:
                    sock.close()
                except OSError:
                    pass


def convert_frame(raw, swap_bytes, swap_rb):
    data = np.frombuffer(raw, dtype=np.uint8).reshape(HEIGHT, WIDTH, 2)
    if swap_bytes:
        data = np.ascontiguousarray(data[:, :, ::-1])

    code = cv2.COLOR_BGR5652RGB if swap_rb else cv2.COLOR_BGR5652BGR
    return cv2.cvtColor(data, code)


def gray_world_wb(image):
    """Subtle gray-world white balance correction."""
    avg = image.mean(axis=(0, 1))
    gray_mean = avg.mean()
    scale = np.clip(gray_mean / np.maximum(avg, 1.0), 0.7, 1.4)
    return np.clip(image.astype(np.float32) * scale, 0, 255).astype(np.uint8)


def process_frame(raw, swap_bytes, swap_rb, denoise_strength, sharpness, auto_wb):
    image = convert_frame(raw, swap_bytes, swap_rb)

    # Focus metric on native 160x120 resolution before filtering
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    focus_score = float(cv2.Laplacian(gray, cv2.CV_64F).var())

    if auto_wb:
        image = gray_world_wb(image)

    # Separate luma (Y) and chroma (Cr/Cb): smooth color speckles without blurring edges
    if denoise_strength > 0:
        ycrcb = cv2.cvtColor(image, cv2.COLOR_BGR2YCrCb)
        y, cr, cb = cv2.split(ycrcb)
        cr = cv2.GaussianBlur(cr, (5, 5), 1.4)
        cb = cv2.GaussianBlur(cb, (5, 5), 1.4)
        y = cv2.bilateralFilter(
            y, d=5, sigmaColor=denoise_strength, sigmaSpace=denoise_strength
        )
        image = cv2.cvtColor(cv2.merge([y, cr, cb]), cv2.COLOR_YCrCb2BGR)

    # Two-stage Lanczos4 upscale with mid-stage unsharp mask for crisp, non-blocky edges
    mid = cv2.resize(image, (320, 240), interpolation=cv2.INTER_LANCZOS4)
    if sharpness > 0:
        blurred = cv2.GaussianBlur(mid, (0, 0), 1.0)
        mid = cv2.addWeighted(mid, 1.0 + sharpness, blurred, -sharpness, 0)

    upscaled = cv2.resize(mid, (800, 600), interpolation=cv2.INTER_LANCZOS4)
    return upscaled, focus_score


def main():
    global running

    thread = threading.Thread(target=receiver, daemon=True)
    thread.start()

    cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WINDOW_NAME, 960, 720)

    # Default 0/0 matches I2SCamera little-endian RGB565 -> OpenCV BGR
    cv2.createTrackbar("Swap Bytes", WINDOW_NAME, 0, 1, lambda x: None)
    cv2.createTrackbar("Swap Colours", WINDOW_NAME, 0, 1, lambda x: None)
    cv2.createTrackbar("Denoise", WINDOW_NAME, 16, 50, lambda x: None)
    cv2.createTrackbar("Sharpness", WINDOW_NAME, 6, 15, lambda x: None)
    cv2.createTrackbar("Auto WB", WINDOW_NAME, 0, 1, lambda x: None)

    print("\nAI Cap running!")
    print("Press S to save a snapshot, Q to quit.")

    last_rendered_id = -1
    last_display = None

    try:
        while True:
            with lock:
                raw = latest
                fid = latest_id
                fps = receive_fps

            if raw is not None and (fid != last_rendered_id or last_display is None):
                swap_bytes = cv2.getTrackbarPos("Swap Bytes", WINDOW_NAME)
                swap_rb = cv2.getTrackbarPos("Swap Colours", WINDOW_NAME)
                denoise_strength = cv2.getTrackbarPos("Denoise", WINDOW_NAME)
                sharpness = cv2.getTrackbarPos("Sharpness", WINDOW_NAME) / 10.0
                auto_wb = cv2.getTrackbarPos("Auto WB", WINDOW_NAME)

                image, focus_score = process_frame(
                    raw, swap_bytes, swap_rb, denoise_strength, sharpness, auto_wb
                )

                cv2.putText(
                    image,
                    f"AI CAP | {fps:.2f} FPS | Focus: {focus_score:.0f}",
                    (15, 30),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (0, 255, 0),
                    2,
                )
                cv2.putText(
                    image,
                    "160x120 RGB565 | S: Snapshot | Q: Quit",
                    (15, 58),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.5,
                    (255, 255, 255),
                    1,
                )

                last_display = image
                last_rendered_id = fid
                cv2.imshow(WINDOW_NAME, last_display)

            key = cv2.waitKey(15) & 0xFF
            if key == ord("q"):
                break
            elif key == ord("s") and last_display is not None:
                fname = time.strftime("snapshot_%Y%m%d_%H%M%S.png")
                cv2.imwrite(fname, last_display)
                print(f"Saved {fname}")

    finally:
        running = False
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
