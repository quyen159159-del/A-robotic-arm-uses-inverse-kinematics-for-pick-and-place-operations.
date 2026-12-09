

import os
os.environ["OPENCV_VIDEOIO_MSMF_ENABLE_HW_TRANSFORMS"] = "0"  # mở camera MSMF nhanh hơn (đặt trước khi import cv2)

import time
import cv2
import numpy as np

import Config_ck
from State import S
from Camera_ck import Camera
from Kinematics import report_servo_angles
from Serial_comm import open_serial, send_cmd, set_belt, emergency_stop
from Vision import (
    load_calibration,
    mouse_cb,
    show_tune_view,
    detect,
    draw_calibration,
    draw_roi_and_axes,
    draw_plan,
)
from Tracker import update_tracks, update_belt, track_ready, prune_pick_log
from Planner import try_auto_pick, start_pick_and_place


def process_frame(frame, t_frame, ser):
    """Phát hiện, theo dõi, đo tốc độ băng chuyền, vẽ giao diện và kích hoạt gắp AUTO."""
    frame = cv2.rotate(frame, cv2.ROTATE_90_COUNTERCLOCKWISE)
    # frame = cv2.flip(frame, 1)

    if S["tune"] and not S["calibrating"]:
        S["hsv_full"] = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
        show_tune_view(S["hsv_full"])

    if S["calibrating"]:
        draw_calibration(frame)
        return frame

    now = time.perf_counter()
    dets = detect(frame)
    S["dets"] = dets
    draw_roi_and_axes(frame)

    update_tracks(dets, t_frame, now)
    if not S["busy"] and now - S["last_done"] >= Config_ck.POST_PICK_COOLDOWN_S:
        update_belt(now)

    auto_col = (0, 255, 0) if S["auto"] else (0, 165, 255)
    cv2.putText(
        frame,
        f"AUTO: {'ON' if S['auto'] else 'OFF'} (phim 'a')" + ("  [ROBOT CHAY]" if S["busy"] else ""),
        (10, 62), cv2.FONT_HERSHEY_SIMPLEX, 0.55, auto_col, 2,
    )
    cv2.putText(
        frame,
        f"BANG TAI: {'ON' if S['belt_on'] else 'OFF'}  v={S['belt_speed']:.1f}mm/s"
        f"{'' if S['belt_valid'] else ' (chua do)'}  tre={S['latency'] * 1000:.0f}ms",
        (10, 84), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 0), 2,
    )
    if S["tune"]:
        cv2.putText(
            frame,
            "TUNE: bam vao vat de xem HSV | k: xoa mau | t: thoat  " + S["tune_txt"],
            (10, 106), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 255), 2,
        )

    for tr in S["tracks"]:
        cv2.drawContours(frame, [np.int32(cv2.boxPoints(tr["rect"]))], 0, tr["color"], 2)
        u, v = map(int, tr["rect"][0])
        cv2.circle(frame, (u, v), 4, (255, 255, 255), -1)
        if tr["bad"]:
            status = "BO QUA"
        elif track_ready(tr, now):
            status = "READY"
        else:
            status = "THEO DOI"
        cv2.putText(
            frame,
            f"{tr['name']}#{tr['id']} X:{tr['x']:.0f} Y:{tr['y']:.0f} [{status}]",
            (u - 70, v - 15), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (0, 255, 255), 2,
        )
    draw_plan(frame, now)

    prune_pick_log(now)
    try_auto_pick(ser, now)
    return frame


def main():
    load_calibration()
    cam = Camera(Config_ck.CAMERA_SOURCE)
    ser = open_serial()
    cv2.namedWindow("Vision")
    cv2.setMouseCallback("Vision", mouse_cb)

    print("      t = CHẾ ĐỘ CHỈNH MÀU (bấm vào vật để xem HSV; cửa sổ Mask hiện vùng được nhận)")
    print("      x hoặc ESC = DỪNG KHẨN (huỷ chuỗi, dừng tay + băng chuyền, tắt AUTO) | AUTO mặc định TẮT, bấm a để bật")
    print("Phím: q = thoát | c = hiệu chuẩn lại | z = huỷ điểm vừa bấm | a = bật/tắt tự động gắp")
    print("      b = bật/tắt băng chuyền | [ ] = giảm/tăng độ trễ bù | m = gắp thủ công 1 vật")
    print("      SPACE = tính góc servo | o = mở kẹp | g = đóng kẹp | h = về HOME")

    if Config_ck.CONVEYOR_AUTOSTART and ser is not None:
        set_belt(ser, True)

    last_t = 0.0
    view = None
    try:
        while True:
            frame, t_frame = cam.read(last_t)
            if frame is not None:
                last_t = t_frame
                view = process_frame(frame, t_frame, ser)
            else:
                time.sleep(0.002)

            if view is not None:
                show = view
                if time.perf_counter() - cam.t_frame > Config_ck.CAMERA_STALE_S:
                    show = view.copy()
                    cv2.putText(
                        show, "CAMERA MAT TIN HIEU - tam dung tu dong gap",
                        (10, 130), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 255), 2,
                    )
                cv2.imshow("Vision", show)

            key = cv2.waitKey(1) & 0xFF

            if key == ord("q"):
                break
            elif key in (ord("x"), 27):
                emergency_stop(ser)
            elif key == ord("t") and not S["calibrating"]:
                S["tune"] = not S["tune"]
                S["samples"].clear()
                S["tune_txt"] = ""
                if S["tune"]:
                    S["auto"] = False
                    print("CHẾ ĐỘ CHỈNH MÀU: BẬT (AUTO đã tắt). Bấm vào vật để xem HSV, k = xoá mẫu, t = thoát.")
                else:
                    S["hsv_full"] = None
                    try:
                        cv2.destroyWindow(Config_ck.TUNE_WINDOW)
                    except cv2.error:
                        pass
                    print("Chế độ chỉnh màu: TẮT")
            elif key == ord("k") and S["tune"]:
                S["samples"].clear()
                S["tune_txt"] = ""
                print("[TUNE] đã xoá các điểm mẫu")
            elif key == ord("c"):
                S["calibrating"], S["pts"] = True, []
                S["tracks"].clear()
            elif key == ord("z") and S["calibrating"] and S["pts"]:
                S["pts"].pop()
            elif key == ord("a"):
                S["auto"] = not S["auto"]
                print(f"Chế độ tự động gắp: {'BẬT' if S['auto'] else 'TẮT'}")
            elif key == ord("b"):
                if S["busy"]:
                    print("Robot đang chạy chuỗi gắp - thả, chờ xong rồi bật/tắt băng chuyền (hoặc bấm x để dừng khẩn).")
                else:
                    set_belt(ser, not S["belt_on"])
            elif key in (ord("["), ord("]")):
                step = Config_ck.LATENCY_STEP_S if key == ord("]") else -Config_ck.LATENCY_STEP_S
                S["latency"] = max(0.0, S["latency"] + step)
                print(
                    f"Độ trễ bù = {S['latency'] * 1000:.0f} ms "
                    "(tay tới SAU vật -> tăng bằng ']' | tay tới TRƯỚC vật -> giảm bằng '[')"
                )
            elif key == 32 and not S["calibrating"]:
                S["valid"] = report_servo_angles(S.get("dets", []))
            elif key == ord("m") and not S["calibrating"]:
                start_pick_and_place(ser)
            elif key in (ord("o"), ord("g"), ord("h")):
                if S["busy"]:
                    print("Robot đang chạy chuỗi gắp - thả, chờ xong rồi thao tác tay.")
                else:
                    send_cmd(ser, {ord("o"): "O", ord("g"): "C", ord("h"): "H"}[key])
                    S["arm_q"] = None
    finally:
        cam.stop()
        S["abort"].set()
        if ser is not None:
            try:
                ser.write(b"S\n" if S["busy"] else b"B,0\n")
                time.sleep(0.05)
                ser.close()
            except Exception:
                pass
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
