import socket
import time
import numpy as np
import cv2

ESP32_IP = "192.168.0.106"
PORT = 80
WIDTH = 160
HEIGHT = 120
FRAME_SIZE = WIDTH * HEIGHT * 2
WINDOW_NAME = "AI Cap - Camera Test"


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


def connect_raw_stream():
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

    return sock


def process_frame(raw, denoise=16, sharpness=0.65):
    # I2SCamera packs little-endian RGB565; COLOR_BGR5652BGR outputs OpenCV BGR directly
    data = np.frombuffer(raw, dtype=np.uint8).reshape(HEIGHT, WIDTH, 2)
    image = cv2.cvtColor(data, cv2.COLOR_BGR5652BGR)

    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    focus_score = float(cv2.Laplacian(gray, cv2.CV_64F).var())

    # Separate luma (Y) and chroma (Cr/Cb): smooth color speckles without blurring edges
    if denoise > 0:
        ycrcb = cv2.cvtColor(image, cv2.COLOR_BGR2YCrCb)
        y, cr, cb = cv2.split(ycrcb)
        cr = cv2.GaussianBlur(cr, (5, 5), 1.4)
        cb = cv2.GaussianBlur(cb, (5, 5), 1.4)
        y = cv2.bilateralFilter(y, d=5, sigmaColor=denoise, sigmaSpace=denoise)
        image = cv2.cvtColor(cv2.merge([y, cr, cb]), cv2.COLOR_YCrCb2BGR)

    # Two-stage Lanczos4 upscale with mid-stage unsharp mask for crisp, non-blocky edges
    mid = cv2.resize(image, (320, 240), interpolation=cv2.INTER_LANCZOS4)
    if sharpness > 0:
        blurred = cv2.GaussianBlur(mid, (0, 0), 1.0)
        mid = cv2.addWeighted(mid, 1.0 + sharpness, blurred, -sharpness, 0)

    display = cv2.resize(mid, (800, 600), interpolation=cv2.INTER_LANCZOS4)
    return display, focus_score


def main():
    print(f"Connecting to ESP32 camera at {ESP32_IP}:{PORT}/raw ...")
    sock = None
    fps = 0.0
    count = 0
    fps_start = time.time()

    try:
        while True:
            try:
                if sock is None:
                    sock = connect_raw_stream()
                    print("Connected to /raw stream! Press S to save snapshot, Q to quit.")
                    count = 0
                    fps_start = time.time()

                raw = receive_exact(sock, FRAME_SIZE)
                frame, focus_score = process_frame(raw)

                count += 1
                elapsed = time.time() - fps_start
                if elapsed >= 2.0:
                    fps = count / elapsed
                    count = 0
                    fps_start = time.time()

                cv2.putText(
                    frame,
                    f"AI Cap | {fps:.2f} FPS | Focus: {focus_score:.0f}",
                    (15, 30),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (0, 255, 0),
                    2,
                )
                cv2.imshow(WINDOW_NAME, frame)

            except Exception as e:
                print("Connection error:", e)
                if sock:
                    try:
                        sock.close()
                    except OSError:
                        pass
                    sock = None
                time.sleep(1.5)

            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            elif key == ord("s") and "frame" in locals():
                fname = time.strftime("test_snapshot_%Y%m%d_%H%M%S.png")
                cv2.imwrite(fname, frame)
                print(f"Saved {fname}")

    finally:
        if sock:
            try:
                sock.close()
            except OSError:
                pass
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
