#!/usr/bin/env python3
"""
Koordinat tabanlı, temiz ve tek turlu UR10e + VGC10 (SuctionPlugin) Pick & Place düğümü.

Gemini/kamera bağımlılığı yoktur: kutunun ve bırakma noktasının (x, y, z)
koordinatları doğrudan verilir. SmolVLA veri toplama veya hızlı simülasyon
testleri için sadeleştirilmiştir.

Kullanım:
    source /opt/ros/humble/setup.bash
    source ~/colcon_ws/install/setup.bash
    python3 ~/colcon_ws/src/pymoveit2_real/examples/auto_pick_place.py
    python3 ~/colcon_ws/src/pymoveit2_real/examples/auto_pick_place.py \
        --pick 0.649 0.059 0.882 --place 0.649 0.250 0.882
"""

from __future__ import annotations

import argparse
import re
import subprocess
import threading
import time
from typing import List, Optional, Sequence, Tuple

import numpy as np
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool

from pymoveit2_real import MoveIt2
from pymoveit2_real.robots import ur as robot
from gemini_robotics_ros.grasp import approach_quaternion, quaternion_to_matrix

# Emme kabı geometrisi (measure_tcp ile doğrulanmış değerler):
# ur10e_suction_cup link orijininden kabın ağzına olan ofset (84.2 mm).
TOOL_APPROACH_VECTOR = (0.8660254, 0.5, 0.0)
TOOL_TIP_OFFSET = np.array([0.07292, 0.0421, 0.0], dtype=np.float64)

# Güvenli ve tarafsız başlangıç / bitiş pozu (ray=1.0 m: hücrenin tam ortası,
# VLA_Haftalik_Hedefler.docx ile uyumlu; konveyörün de masanın da üstünü kapatmaz)
HOME_JOINTS = [
    1.0,
    -1.0559929052936,
    -0.7089381974986573,
    0.517733399068014,
    -2.9496828518309535,
    1.055835247039795,
    0.002240318339318037,
]

# RedCube üst yüzey ofseti (RedCube.sdf: link orijininden +7.5 mm)
REDCUBE_TOP_Z_OFFSET = 0.0075

# Ön tanımlı bırakma hedefleri (emme kabı ucunun bırakma anındaki world XYZ'si)
# RedCube model orijini: X=0.8397, Z=1.2175 -> kap ucu Z = 1.2175 + 0.0075 = 1.2250
# Gözler arası Y adımı: 1.2062 - 0.9942 = +0.2120 m
PLACE_TARGETS = {
    "toolkit1": (0.8397, 0.9942, 1.2175 + REDCUBE_TOP_Z_OFFSET),
    "toolkit2": (0.8397, 1.2062, 1.2175 + REDCUBE_TOP_Z_OFFSET),
    "toolkit3": (0.8397, 1.4182, 1.2175 + REDCUBE_TOP_Z_OFFSET),
    "toolkit4": (0.8397, 1.6302, 1.2175 + REDCUBE_TOP_Z_OFFSET),
}


def install_spin_once_guard():
    """pymoveit2'nin dahili spin_once çağrısının MultiThreadedExecutor ile
    çakışmasını engeller."""
    original_spin_once = rclpy.spin_once

    def guarded_spin_once(node, *, executor=None, timeout_sec=None):
        if executor is None and node.executor is not None:
            time.sleep(0.02 if timeout_sec is None else min(timeout_sec, 0.02))
            return
        return original_spin_once(node, executor=executor, timeout_sec=timeout_sec)

    rclpy.spin_once = guarded_spin_once


class AutoPickPlaceNode(Node):
    def __init__(self, velocity: float = 0.3, acceleration: float = 0.3):
        super().__init__("auto_pick_place")
        cbg = ReentrantCallbackGroup()

        self.end_effector = f"{robot.prefix}suction_cup"
        self.arm = MoveIt2(
            node=self,
            joint_names=robot.joint_names(),
            base_link_name="world",
            end_effector_name=self.end_effector,
            group_name=robot.MOVE_GROUP_ARM,
            callback_group=cbg,
        )
        self.arm.planner_id = "RRTConnectkConfigDefault"
        self.arm.max_velocity = velocity
        self.arm.max_acceleration = acceleration
        self.arm.cartesian_avoid_collisions = True
        self.arm.allowed_planning_time = 5.0
        self.arm.num_planning_attempts = 5

        # Gazebo SuctionPlugin (/suction/enable -> std_msgs/Bool)
        self.suction_pub = self.create_publisher(Bool, "/suction/enable", 10)

        # Yukarıdan dik iniş için sabit kuaterniyon (yüzey normali = +Z)
        self.top_down_quat = approach_quaternion(
            surface_normal_world=(0.0, 0.0, 1.0),
            approach_vector=TOOL_APPROACH_VECTOR,
        )
        self.get_logger().info(
            f"AutoPickPlaceNode hazır | ee={self.end_effector} "
            f"quat={[round(v, 4) for v in self.top_down_quat]}"
        )

    def _tip_to_frame(
        self, tip_xyz: Sequence[float], quat_xyzw: Sequence[float]
    ) -> Tuple[float, float, float]:
        """Kap ağzı `tip_xyz` noktasına gelsin diye link orijinini hesaplar."""
        rot = quaternion_to_matrix(quat_xyzw)
        frame = np.asarray(tip_xyz, dtype=np.float64) - rot @ TOOL_TIP_OFFSET
        return (float(frame[0]), float(frame[1]), float(frame[2]))

    def set_suction(self, enable: bool, repeat: int = 5, delay: float = 0.05) -> None:
        msg = Bool()
        msg.data = enable
        for _ in range(repeat):
            self.suction_pub.publish(msg)
            time.sleep(delay)
        state = "AÇIK (True)" if enable else "KAPALI (False)"
        self.get_logger().info(f"Vakum -> {state}")

    def _set_planner(self, pipeline_id: str, planner_id: str) -> None:
        self.arm.pipeline_id = pipeline_id
        self.arm.planner_id = planner_id

    def move_joints(self, joints: List[float], label: str, retries: int = 2) -> bool:
        self._set_planner("ompl", "RRTConnectkConfigDefault")
        for attempt in range(1, retries + 1):
            self.get_logger().info(f"[JOINT] {label} (deneme {attempt}/{retries})")
            self.arm.move_to_configuration(joints)
            if self.arm.wait_until_executed():
                return True
            time.sleep(0.2)
        self.get_logger().error(f"[JOINT] Başarısız: {label}")
        return False

    def move_tip(
        self,
        tip_xyz: Tuple[float, float, float],
        label: str,
        cartesian: bool = False,
        quat_xyzw: Sequence[float] | None = None,
        retries: int = 2,
    ) -> bool:
        quat = self.top_down_quat if quat_xyzw is None else quat_xyzw
        frame_xyz = self._tip_to_frame(tip_xyz, quat)

        # Serbest (non-cartesian) hareketlerde: pick_ik'nin rastgele ters kol/bilek
        # dalı seçip robotu kendi etrafında döndürmesini önlemek için mevcut poza
        # EN YAKIN IK dalını (nearest_branch_ik) bulup doğrudan eklem hedefiyle git.
        if not cartesian and hasattr(self.arm, "nearest_branch_ik"):
            branches = self.arm.nearest_branch_ik(
                position=frame_xyz,
                quat_xyzw=quat,
                ik_link_name=self.end_effector,
                seed_attempts=10,
                random_seeds=4,
                ik_timeout=0.1,
                avoid_collisions=True,
                unwind=True,
            )
            if branches:
                best_joints, travel_rad = branches[0]
                self.get_logger().info(
                    f"[IK] {label}: {len(branches)} dal bulundu, en yakını seçildi "
                    f"(toplam dönüş {travel_rad:.2f} rad)"
                )
                if self.move_joints(best_joints, label, retries=retries):
                    return True
            else:
                self.get_logger().warn(
                    f"[IK] {label}: nearest_branch_ik çözüm bulamadı, move_to_pose deneniyor."
                )

        self._set_planner("ompl", "RRTConnectkConfigDefault")
        for attempt in range(1, retries + 1):
            self.get_logger().info(
                f"[POSE] {label} (cartesian={cartesian}, deneme {attempt}/{retries}) "
                f"uç=({tip_xyz[0]:.3f}, {tip_xyz[1]:.3f}, {tip_xyz[2]:.3f}) "
                f"frame=({frame_xyz[0]:.3f}, {frame_xyz[1]:.3f}, {frame_xyz[2]:.3f})"
            )
            self.arm.move_to_pose(
                position=frame_xyz,
                quat_xyzw=quat,
                cartesian=cartesian,
            )
            if self.arm.wait_until_executed():
                return True
            time.sleep(0.3)
        self.get_logger().error(f"[POSE] Başarısız: {label}")
        return False

    def run_pick_and_place(
        self,
        pick_xyz: Tuple[float, float, float],
        place_xyz: Tuple[float, float, float],
        approach_m: float = 0.12,
        touch_offset_m: float = -0.008,
        lift_m: float = 0.15,
        place_height_m: float = 0.035,
        go_home: bool = True,
    ) -> bool:
        px, py, pz = pick_xyz
        dx, dy, dz = place_xyz

        # Başlangıçta vakumu sıfırla
        self.set_suction(False, repeat=2, delay=0.05)

        if go_home and not self.move_joints(HOME_JOINTS, "HOME_START"):
            return False

        # 1) Kutunun üstüne yaklaş
        if not self.move_tip((px, py, pz + approach_m), "APPROACH_PICK", cartesian=False):
            return False

        # 2) Kutunun üst yüzeyine dik in
        if not self.move_tip((px, py, pz + touch_offset_m), "TOUCH_PICK", cartesian=True):
            return False

        # 3) Vakumu aç ve temasın oturması için kısa bekle
        self.set_suction(True)
        time.sleep(0.4)

        # 4) Kutuyu dik kaldır
        if not self.move_tip((px, py, pz + lift_m), "LIFT_PICK", cartesian=True):
            return False

        # 5) Bırakma noktasının üstüne git
        if not self.move_tip((dx, dy, dz + approach_m + place_height_m), "APPROACH_PLACE", cartesian=False):
            return False

        # 6) Bırakma yüzeyine indir (kutu yüksekliği kadar pay bırakarak)
        if not self.move_tip((dx, dy, dz + place_height_m), "TOUCH_PLACE", cartesian=True):
            return False

        # 7) Vakumu kapat ve bırak
        self.set_suction(False)
        time.sleep(0.3)

        # 8) Yukarı çekil
        if not self.move_tip((dx, dy, dz + approach_m + place_height_m), "RETREAT_PLACE", cartesian=True):
            return False

        if go_home and not self.move_joints(HOME_JOINTS, "HOME_END"):
            return False

        self.get_logger().info("Pick & Place başarıyla tamamlandı!")
        return True


def get_model_top_from_gazebo(
    model_name: str = "RedCube",
    top_z_offset: float = 0.0075,
    timeout_sec: float = 5.0,
) -> Tuple[float, float, float]:
    """Gazebo dünyasından `gz model -m <model_name> -p` ile modelin anlık
    (x, y, z) konumunu okuyup üst yüzey merkezini döndürür.

    RedCube.sdf'te kutu (30 mm yüksek) link orijininden -22.5 mm .. +7.5 mm
    aralığındadır; bu yüzden varsayılan `top_z_offset = +0.0075` m'dir.
    """
    out = subprocess.check_output(
        ["gz", "model", "-m", model_name, "-p"],
        text=True,
        stderr=subprocess.STDOUT,
        timeout=timeout_sec,
    )
    match = re.search(
        r"Pose\s*\[\s*XYZ\s*\(m\)\s*\].*?\n\s*\[\s*([^\]]+)\s*\]",
        out,
    )
    if not match:
        raise RuntimeError(
            f"Gazebo'da '{model_name}' pozu okunamadı. Çıktı:\n{out.strip()}"
        )
    parts = [float(v) for v in match.group(1).split()]
    if len(parts) != 3:
        raise RuntimeError(f"Beklenmeyen XYZ formatı: {match.group(1)!r}")
    return (parts[0], parts[1], parts[2] + top_z_offset)


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Koordinat / Gazebo tabanlı UR10e + VGC10 Pick & Place")
    parser.add_argument(
        "--pick", type=float, nargs=3, default=None,
        metavar=("X", "Y", "Z"),
        help="Kutunun üst yüzey merkezi (verilmezse Gazebo'dan --model ile otomatik çekilir)",
    )
    parser.add_argument(
        "--model", type=str, default="RedCube",
        help="--pick verilmediğinde Gazebo'dan okunacak model adı (varsayılan: RedCube)",
    )
    parser.add_argument(
        "--top-z-offset", type=float, default=0.0075,
        help="Model orijininden üst yüzeye Z ofseti (RedCube için 0.0075 m)",
    )
    parser.add_argument(
        "--target", type=str, choices=sorted(PLACE_TARGETS.keys()), default=None,
        help="Ön tanımlı bırakma hedefi (toolkit1 | toolkit2 | toolkit3 | toolkit4)",
    )
    parser.add_argument(
        "--place", type=float, nargs=3, default=None,
        metavar=("X", "Y", "Z"),
        help="Özel bırakma yüzey noktası (metre, world frame; --target verilmezse kullanılır)",
    )
    parser.add_argument("--approach", type=float, default=0.12, help="Yaklaşma yüksekliği (m)")
    parser.add_argument("--touch-offset", type=float, default=-0.008, help="Temas bastırma ofseti (m)")
    parser.add_argument("--lift", type=float, default=0.15, help="Kaldırma yüksekliği (m)")
    parser.add_argument("--place-height", type=float, default=0.035, help="Özel --place için kutu yüksekliği payı (m)")
    parser.add_argument("--velocity", type=float, default=0.3, help="Hız oranı (0-1)")
    parser.add_argument("--accel", type=float, default=0.3, help="İvme oranı (0-1)")
    parser.add_argument("--no-home", action="store_true", help="Başta/sonda HOME pozuna gitme")
    return parser.parse_args()


def main() -> None:
    args = parse_args()

    if args.pick is not None:
        pick_xyz = tuple(args.pick)
    else:
        pick_xyz = get_model_top_from_gazebo(args.model, args.top_z_offset)
        print(
            f"Gazebo '{args.model}' konumu okundu (üst yüzey): "
            f"({pick_xyz[0]:.4f}, {pick_xyz[1]:.4f}, {pick_xyz[2]:.4f})"
        )

    if args.target is not None:
        place_xyz = PLACE_TARGETS[args.target]
        # PLACE_TARGETS zaten kutunun bırakılacağı kap ucu Z'sini içerir
        place_height_m = 0.0
        print(
            f"Hedef '{args.target}' seçildi (kap ucu bırakma noktası): "
            f"({place_xyz[0]:.4f}, {place_xyz[1]:.4f}, {place_xyz[2]:.4f})"
        )
    elif args.place is not None:
        place_xyz = tuple(args.place)
        place_height_m = args.place_height
    else:
        place_xyz = PLACE_TARGETS["toolkit1"]
        place_height_m = 0.0
        print(
            f"Varsayılan hedef 'toolkit1' seçildi: "
            f"({place_xyz[0]:.4f}, {place_xyz[1]:.4f}, {place_xyz[2]:.4f})"
        )

    install_spin_once_guard()

    rclpy.init()
    node = AutoPickPlaceNode(velocity=args.velocity, acceleration=args.accel)
    executor = MultiThreadedExecutor(2)
    executor.add_node(node)

    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    try:
        # Joint states ve action server bağlantısı için kısa bekleme
        time.sleep(1.0)
        ok = node.run_pick_and_place(
            pick_xyz=pick_xyz,
            place_xyz=place_xyz,
            approach_m=args.approach,
            touch_offset_m=args.touch_offset,
            lift_m=args.lift,
            place_height_m=place_height_m,
            go_home=not args.no_home,
        )
        if not ok:
            raise SystemExit(1)
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
