"""ROS'suz testler: seri çerçeve çözücü ve Wi-Fi (MJPEG) okuyucu.  colcon test --packages-select roscar_kamera
ya da paket klasöründe:  python -m pytest test"""
import os
import struct
import sys
import threading
from http.server import BaseHTTPRequestHandler, HTTPServer

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from roscar_kamera.kaynak import RcamCozucu, mjpeg_kareler   # noqa: E402

JPG1 = b"\xff\xd8" + bytes(range(200)) + b"\xff\xd9"
JPG2 = b"\xff\xd8" + b"RCAM icinde RCAM" * 50 + b"\xff\xd9"      # içinde 'RCAM' geçen kare de doğru ayrılmalı


def cerceve(j):
    return b"RCAM" + struct.pack("<I", len(j)) + j


def test_rcam_parca_parca():
    akis = b"\nKAMERA HAZIR PID=0x5640\n" + cerceve(JPG1) + b"\nKAMERA HIZ 10.0 kare/s\n" + cerceve(JPG2)
    c, kareler, satirlar = RcamCozucu(), [], []
    for i in range(0, len(akis), 7):            # seri port gibi küçük parçalar
        k, s = c.besle(akis[i:i + 7])
        kareler += k
        satirlar += s
    assert kareler == [JPG1, JPG2]
    assert "KAMERA HAZIR PID=0x5640" in satirlar


def test_rcam_bozuk_boy_atlanir():
    akis = b"RCAM" + struct.pack("<I", 10_000_000) + b"cop" + cerceve(JPG1)
    k, _ = RcamCozucu().besle(akis)
    assert k == [JPG1]


class Akis(BaseHTTPRequestHandler):
    def do_GET(self):
        sinir = "123456789000000000000987654321"
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace;boundary=" + sinir)
        self.end_headers()
        for j in (JPG1, JPG2, JPG1):              # CameraWebServer app_httpd.cpp biçimi
            self.wfile.write(f"\r\n--{sinir}\r\n".encode())
            self.wfile.write(f"Content-Type: image/jpeg\r\nContent-Length: {len(j)}\r\nX-Timestamp: 1.000000\r\n\r\n".encode())
            self.wfile.write(j)

    def log_message(self, *a):
        pass


def test_mjpeg():
    srv = HTTPServer(("127.0.0.1", 0), Akis)
    threading.Thread(target=srv.handle_request, daemon=True).start()
    kareler = list(mjpeg_kareler(f"http://127.0.0.1:{srv.server_port}/stream"))
    srv.server_close()
    assert kareler == [JPG1, JPG2, JPG1]
