import concurrent.futures
import json
import socket
import struct
import threading
import time
import urllib.request
import numpy as np
import cv2

PROTO_VERSION = 1
TCP_MAGIC = b"AICP"
TCP_HDR_FMT = "<4sIBBH"  # magic(4), frame_id(u32), proto_ver(u8), mode(u8), payload_len(u16)
TCP_HDR_SIZE = struct.calcsize(TCP_HDR_FMT)

UDP_MAGIC = b"AICU"
UDP_HDR_FMT = "<4sIHBBH"  # magic(4), frame_id(u32), chunk_idx(u16), total_chunks(u8), mode(u8), chunk_bytes(u16)
UDP_HDR_SIZE = struct.calcsize(UDP_HDR_FMT)
UDP_PORT = 8888

MODE_NAMES = {0: "RGB565", 1: "RGB332", 2: "GRAY8"}

# Transport: "tcp" (reliable default) or "udp" (experimental)
TRANSPORT = "tcp"
MANUAL_FALLBACK_IPS = ["192.168.0.101", "192.168.0.106"]
PORT = 80
ESP32_IP = MANUAL_FALLBACK_IPS[0]

DEFAULT_WIDTH = 160
DEFAULT_HEIGHT = 120
WINDOW_NAME = "AI Cap - Live Camera"
YOLO_MODE = False  # Set True when integrating YOLO so heavy display filters default to OFF

state_lock = threading.Lock()
latest_raw = None
latest_id = 0
latest_frame_num = 0
latest_mode = "RGB565"
latest_width = DEFAULT_WIDTH
latest_height = DEFAULT_HEIGHT
receive_fps = 0.0
dropped_frames = 0
sync_resets = 0
conn_status = "Connecting..."
esp_info = {}
running = True


def get_active_subnet_prefix():
    """Determine active local IPv4 subnet without relying on gethostbyname(gethostname())."""
    for target in (("192.168.0.1", 80), ("8.8.8.8", 80)):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.connect(target)
            ip = s.getsockname()[0]
            if ip and not ip.startswith("127."):
                return ".".join(ip.split(".")[:3])
        except OSError:
            pass
        finally:
            s.close()
    return "192.168.0"


def fetch_status(ip, timeout=0.8):
    try:
        with urllib.request.urlopen(f"http://{ip}:{PORT}/status", timeout=timeout) as r:
            data = json.loads(r.read().decode())
            if data.get("device") == "AI_CAP" or ("xres" in data and "yres" in data):
                return data
    except Exception:
        pass
    return None


def discover_esp32():
    """Check manual fallback IPs first, then scan active /24 subnet via /status."""
    for ip in MANUAL_FALLBACK_IPS:
        info = fetch_status(ip, timeout=0.8)
        if info:
            return ip, info

    prefix = get_active_subnet_prefix()
    candidates = [f"{prefix}.{i}" for i in range(100, 150) if f"{prefix}.{i}" not in MANUAL_FALLBACK_IPS]

    def probe(ip):
        info = fetch_status(ip, timeout=0.6)
        return (ip, info) if info else None

    with concurrent.futures.ThreadPoolExecutor(max_workers=20) as ex:
        for res in ex.map(probe, candidates):
            if res:
                return res
    return None, None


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


def resync_and_read_header(sock, expected_bytes):
    """Read 12-byte AICP header; resynchronize on magic bytes if stream shifted."""
    global sync_resets
    window = bytearray(receive_exact(sock, TCP_HDR_SIZE))
    while True:
        magic, frame_id, proto_ver, mode_id, payload_len = struct.unpack(TCP_HDR_FMT, window)
        if (
            magic == TCP_MAGIC
            and proto_ver == PROTO_VERSION
            and mode_id in MODE_NAMES
            and payload_len in (expected_bytes, DEFAULT_WIDTH * DEFAULT_HEIGHT, DEFAULT_WIDTH * DEFAULT_HEIGHT * 2)
        ):
            return frame_id, MODE_NAMES[mode_id], payload_len

        with state_lock:
            sync_resets += 1
        b = sock.recv(1)
        if not b:
            raise ConnectionError("ESP32 disconnected during resync")
        window = window[1:] + b


def parse_http_headers(header_bytes):
    headers = {}
    for line in header_bytes.decode(errors="replace").split("\r\n")[1:]:
        if ":" in line:
            k, v = line.split(":", 1)
            headers[k.strip().lower()] = v.strip()
    return headers


def connect_raw_stream(ip):
    sock = socket.create_connection((ip, PORT), timeout=6)
    sock.settimeout(10)
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 65536)
    sock.sendall(b"GET /raw HTTP/1.1\r\nHost: esp32\r\nConnection: close\r\n\r\n")

    header = bytearray()
    while b"\r\n\r\n" not in header:
        chunk = sock.recv(1)
        if not chunk:
            raise ConnectionError("No HTTP response")
        header.extend(chunk)
        if len(header) > 4096:
            raise ConnectionError("HTTP header too large")

    if b"200 OK" not in header:
        raise ConnectionError("ESP32 returned HTTP error")

    hdrs = parse_http_headers(header)
    mode = hdrs.get("x-mode", "RGB565").upper()
    frame_bytes = int(hdrs.get("x-frame-bytes", DEFAULT_WIDTH * DEFAULT_HEIGHT * 2))
    width = int(hdrs.get("x-width", DEFAULT_WIDTH))
    height = int(hdrs.get("x-height", DEFAULT_HEIGHT))
    return sock, mode, frame_bytes, width, height


def tcp_receiver_loop():
    global ESP32_IP, latest_raw, latest_id, latest_frame_num, latest_mode
    global latest_width, latest_height, receive_fps, dropped_frames, conn_status, esp_info

    while running:
        sock = None
        try:
            with state_lock:
                conn_status = "Discovering..."
            ip, info = discover_esp32()
            if not ip:
                ip = ESP32_IP
                info = fetch_status(ip, timeout=1.0) or {}
            ESP32_IP = ip

            sock, mode, frame_bytes, width, height = connect_raw_stream(ip)
            with state_lock:
                esp_info = info or {}
                latest_mode = mode
                latest_width = width
                latest_height = height
                conn_status = f"Connected (TCP {ip})"

            count = 0
            fps_t0 = time.perf_counter()
            last_fnum = None

            while running:
                fnum, pkt_mode, plen = resync_and_read_header(sock, frame_bytes)
                raw = receive_exact(sock, plen)

                if last_fnum is not None and fnum > last_fnum + 1:
                    with state_lock:
                        dropped_frames += (fnum - last_fnum - 1)
                last_fnum = fnum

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
                    latest_frame_num = fnum
                    latest_mode = pkt_mode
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


def udp_receiver_loop():
    """Experimental UDP receiver: discovers peer, sends hello keepalive, reassembles complete frames."""
    global ESP32_IP, latest_raw, latest_id, latest_frame_num, latest_mode
    global receive_fps, dropped_frames, conn_status, esp_info

    while running:
        usock = None
        try:
            with state_lock:
                conn_status = "Discovering (UDP)..."
            ip, info = discover_esp32()
            ip = ip or ESP32_IP
            ESP32_IP = ip

            usock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            usock.settimeout(0.5)
            usock.sendto(b"AICP_HELLO", (ip, UDP_PORT))
            data, _ = usock.recvfrom(64)
            if not data.startswith(b"AICP_ACK"):
                raise ConnectionError("No AICP_ACK")

            with state_lock:
                esp_info = info or {}
                conn_status = f"Connected (UDP {ip})"

            frames_buf = {}
            count = 0
            fps_t0 = time.perf_counter()
            last_hello = time.perf_counter()

            while running:
                if time.perf_counter() - last_hello > 2.5:
                    usock.sendto(b"AICP_HELLO", (ip, UDP_PORT))
                    last_hello = time.perf_counter()

                try:
                    pkt, _ = usock.recvfrom(1500)
                except socket.timeout:
                    # Discard stale incomplete frames
                    now = time.perf_counter()
                    stale = [fid for fid, v in frames_buf.items() if now - v["t0"] > 0.5]
                    for fid in stale:
                        del frames_buf[fid]
                        with state_lock:
                            dropped_frames += 1
                    continue

                if len(pkt) < UDP_HDR_SIZE:
                    continue
                magic, fid, cidx, total_c, mode_id, cbytes = struct.unpack(UDP_HDR_FMT, pkt[:UDP_HDR_SIZE])
                if magic != UDP_MAGIC or mode_id not in MODE_NAMES or len(pkt) < UDP_HDR_SIZE + cbytes:
                    continue

                entry = frames_buf.setdefault(fid, {"t0": time.perf_counter(), "total": total_c, "chunks": {}, "mode": MODE_NAMES[mode_id]})
                entry["chunks"][cidx] = pkt[UDP_HDR_SIZE:UDP_HDR_SIZE + cbytes]

                if len(entry["chunks"]) == entry["total"]:
                    raw = b"".join(entry["chunks"][i] for i in range(entry["total"]) if i in entry["chunks"])
                    mode_name = entry["mode"]
                    del frames_buf[fid]

                    # Purge older incomplete frames
                    for old_fid in [k for k in frames_buf if k < fid]:
                        del frames_buf[old_fid]
                        with state_lock:
                            dropped_frames += 1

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
                        latest_frame_num = fid
                        latest_mode = mode_name
                        if new_fps is not None:
                            receive_fps = new_fps

        except Exception as e:
            if running:
                with state_lock:
                    conn_status = f"UDP Reconnecting ({type(e).__name__})"
                time.sleep(1.5)
        finally:
            if usock:
                try:
                    usock.close()
                except OSError:
                    pass


def convert_frame(raw, mode, width=DEFAULT_WIDTH, height=DEFAULT_HEIGHT, swap_bytes=0, swap_rb=0):
    if mode == "RGB332":
        arr = np.frombuffer(raw, dtype=np.uint8).reshape(height, width).astype(np.uint16)
        r = ((arr >> 5) & 0x07) * 255 // 7
        g = ((arr >> 2) & 0x07) * 255 // 7
        b = (arr & 0x03) * 255 // 3
        return np.stack([b, g, r], axis=-1).astype(np.uint8)

    if mode == "GRAY8":
        gray = np.frombuffer(raw, dtype=np.uint8).reshape(height, width)
        return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)

    # Default: RGB565 (little-endian [low, high] -> OpenCV BGR5652BGR)
    data = np.frombuffer(raw, dtype=np.uint8).reshape(height, width, 2)
    if swap_bytes:
        data = np.ascontiguousarray(data[:, :, ::-1])
    code = cv2.COLOR_BGR5652RGB if swap_rb else cv2.COLOR_BGR5652BGR
    return cv2.cvtColor(data, code)


def run_yolo(frame):
    """Placeholder for future YOLO inference on converted BGR frame."""
    # TODO: Implement YOLO detection here
    return frame


def compute_sharpness_metric(bgr_frame):
    """Image sharpness metric (Laplacian variance on native sensor frame, not physical lens position)."""
    gray = cv2.cvtColor(bgr_frame, cv2.COLOR_BGR2GRAY)
    return float(cv2.Laplacian(gray, cv2.CV_64F).var())


def apply_heavy_filters(image, width=DEFAULT_WIDTH, height=DEFAULT_HEIGHT, denoise=12, sharpness=0.4):
    if denoise > 0:
        ycrcb = cv2.cvtColor(image, cv2.COLOR_BGR2YCrCb)
        y, cr, cb = cv2.split(ycrcb)
        cr = cv2.GaussianBlur(cr, (5, 5), 1.2)
        cb = cv2.GaussianBlur(cb, (5, 5), 1.2)
        y = cv2.bilateralFilter(y, d=5, sigmaColor=denoise, sigmaSpace=denoise)
        image = cv2.cvtColor(cv2.merge([y, cr, cb]), cv2.COLOR_YCrCb2BGR)

    mid = cv2.resize(image, (width * 2, height * 2), interpolation=cv2.INTER_LANCZOS4)
    if sharpness > 0:
        blurred = cv2.GaussianBlur(mid, (0, 0), 0.9)
        mid = cv2.addWeighted(mid, 1.0 + sharpness, blurred, -sharpness, 0)
    return cv2.resize(mid, (640, 480), interpolation=cv2.INTER_LANCZOS4)


def main():
    global running

    filters_enabled = not YOLO_MODE
    target_fn = udp_receiver_loop if TRANSPORT == "udp" else tcp_receiver_loop
    rx_thread = threading.Thread(target=target_fn, daemon=True)
    rx_thread.start()

    cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(WINDOW_NAME, 640, 480)

    cv2.createTrackbar("Swap Bytes", WINDOW_NAME, 0, 1, lambda x: None)
    cv2.createTrackbar("Swap Colours", WINDOW_NAME, 0, 1, lambda x: None)
    cv2.createTrackbar("Denoise", WINDOW_NAME, 12, 40, lambda x: None)
    cv2.createTrackbar("Sharpness", WINDOW_NAME, 4, 15, lambda x: None)

    print(f"AI Cap viewer started (transport={TRANSPORT.upper()})")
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
                fnum = latest_frame_num
                mode = latest_mode
                w = latest_width
                h = latest_height
                rx_fps = receive_fps
                drops = dropped_frames
                resyncs = sync_resets
                status = conn_status
                info = esp_info

            if raw is not None and (fid != last_rendered_id or last_display is None):
                swap_bytes = cv2.getTrackbarPos("Swap Bytes", WINDOW_NAME)
                swap_rb = cv2.getTrackbarPos("Swap Colours", WINDOW_NAME)
                denoise = cv2.getTrackbarPos("Denoise", WINDOW_NAME)
                sharpness = cv2.getTrackbarPos("Sharpness", WINDOW_NAME) / 10.0

                frame = convert_frame(raw, mode, w, h, swap_bytes, swap_rb)
                sharp_score = compute_sharpness_metric(frame)
                frame = run_yolo(frame)

                if filters_enabled:
                    display = apply_heavy_filters(frame, w, h, denoise, sharpness)
                else:
                    display = cv2.resize(frame, (640, 480), interpolation=cv2.INTER_LINEAR)

                disp_count += 1
                dt = time.perf_counter() - disp_t0
                if dt >= 2.0:
                    display_fps = disp_count / dt
                    disp_count = 0
                    disp_t0 = time.perf_counter()

                timing_str = ""
                if "capMs" in info and "sendMs" in info:
                    timing_str = f" | cap:{info['capMs']}ms send:{info['sendMs']}ms"

                color = (0, 255, 0) if status.startswith("Connected") else (0, 165, 255)
                cv2.putText(
                    display,
                    f"{status} | RxFPS:{rx_fps:.2f} DispFPS:{display_fps:.2f}{timing_str}",
                    (12, 24),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.50,
                    color,
                    2,
                )
                cv2.putText(
                    display,
                    f"{w}x{h} {mode} (#{fnum}) | SharpnessMetric:{sharp_score:.0f} | Drops:{drops} Resync:{resyncs} | F:{'ON' if filters_enabled else 'OFF'}",
                    (12, 48),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.44,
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
                last_rendered_id = -1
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
