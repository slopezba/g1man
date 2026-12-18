import argparse
import os
import signal
import socket
import zmq
import cv2
import time
import mujoco
import mujoco.viewer
from threading import Thread
import threading

from unitree_sdk2py_bridge import UnitreeSdk2Bridge, ElasticBand

import config
from standing_pose import HAND_ANGLES, STANDING_ANGLES


locker = threading.Lock()
stopping = False


def place_dex3_standing():
    joints = mj_model.actuator_trnid[:, 0]
    mj_data.qpos[2:7] = mj_model.qpos0[2:7]
    mj_data.qpos[mj_model.jnt_qposadr[joints]] = STANDING_ANGLES + HAND_ANGLES
    mj_data.qvel[:] = 0
    mj_data.qacc_warmstart[:] = 0
    mujoco.mj_forward(mj_model, mj_data)


def ResetServerThread(zip_tie, has_hands):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(('127.0.0.1', 6005))
        sock.settimeout(0.1)
        print("[INFO] Servidor de Teletransporte activo en puerto 6005")

        while not stopping and (viewer is None or viewer.is_running()):
            try:
                data, _ = sock.recvfrom(1024)
                if data == b"reset":
                    print("\n[INFO] 💥 ¡Simulador recibe orden! Teletransportando a G1...")
                    with locker:
                        if zip_tie is not None:
                            zip_tie.place_standing(mj_data)
                            continue
                        if has_hands:
                            place_dex3_standing()
                            continue
                        # 1. Elevamos a la altura de la cadera (Mantenemos X e Y)
                        mj_data.qpos[2] = 0.793

                        # 2. Reseteamos la orientación (Quaternion: W, X, Y, Z) para ponerlo vertical
                        mj_data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]

                        # 3. Ponemos TODOS los motores en su punto 0 (Totalmente rectos)
                        mj_data.qpos[7:] = 0.0

                        # 4. Eliminamos toda inercia de caída
                        mj_data.qvel[:] = 0.0

                        # 5. OBLIGATORIO: Avisar a MuJoCo de que hemos hackeado las físicas
                        mujoco.mj_forward(mj_model, mj_data)

            except socket.timeout:
                pass
            except Exception as e:
                # Ahora, si falla algo al moverlo, ¡nos lo dirá la terminal!
                print(f"[ERROR] Fallo en el teletransporte de MuJoCo: {e}")


def SimulationThread(zip_tie_publisher, hand_publisher, has_hands, zip_tie, tf_executor):
    global mj_data, mj_model

    config.initialize_dds()
    preload = None if zip_tie is None else zip_tie.grasp_preload
    physics_step = None if zip_tie is None or zip_tie.assist is None else zip_tie.assist.step
    unitree = UnitreeSdk2Bridge(mj_model, mj_data, grasp=zip_tie is not None,
                                grasp_preload=preload, physics_step=physics_step)

    if config.USE_JOYSTICK:
        unitree.SetupJoystick(device_id=0, js_type=config.JOYSTICK_TYPE)
    if config.PRINT_SCENE_INFORMATION:
        unitree.PrintSceneInformation()

    next_publication = 0.0
    while not stopping and (viewer is None or viewer.is_running()):
        step_start = time.perf_counter()
        if tf_executor is not None:
            tf_executor.spin_once(timeout_sec=0)

        with locker:
            if config.ENABLE_ELASTIC_BAND:
                if elastic_band.enable:
                    mj_data.xfrc_applied[band_attached_link, :3] = elastic_band.Advance(
                        mj_data.qpos[:3], mj_data.qvel[:3]
                    )
            # Keep the fitted standing pose until FastSAC has read LowState
            # and sent its first motor command.
            unitree.step_simulation(wait_for_low_cmd=has_hands)
            if step_start >= next_publication:
                if zip_tie_publisher is not None:
                    zip_tie_publisher.publish_geometry(mj_model, mj_data)
                if hand_publisher is not None:
                    hand_publisher.publish_positions(mj_data)
                next_publication = step_start + 1.0 / 30.0

        time_until_next_step = mj_model.opt.timestep - (
            time.perf_counter() - step_start
        )
        if time_until_next_step > 0:
            time.sleep(time_until_next_step)


def PhysicsViewerThread():
    while not stopping and (viewer is None or viewer.is_running()):
        locker.acquire()
        viewer.sync()
        locker.release()
        time.sleep(config.VIEWER_DT)

def VisionServerThread():
    with zmq.Context() as context, context.socket(zmq.PUB) as socket_rgb, context.socket(zmq.PUB) as socket_depth:

        # Puerto clásico para la imagen (Para tu GUI y el cerebro)
        socket_rgb.linger = 0
        socket_rgb.bind("tcp://*:5555")

        # Nuevo puerto exclusivo para el Láser (Solo para el cerebro)
        socket_depth.linger = 0
        socket_depth.bind("tcp://*:5556")

        renderer_rgb = mujoco.Renderer(mj_model, height=480, width=640)
        renderer_depth = mujoco.Renderer(mj_model, height=480, width=640)
        renderer_depth.enable_depth_rendering()

        print("[INFO] Servidor RGB en 5555 | Servidor LÁSER en 5556")

        while not stopping and (viewer is None or viewer.is_running()):
            try:
                with locker:
                    renderer_rgb.update_scene(mj_data, camera="realsense")
                    renderer_depth.update_scene(mj_data, camera="realsense")

                pixels_rgb = renderer_rgb.render()
                depth_map = renderer_depth.render()

                bgr_frame = cv2.cvtColor(pixels_rgb, cv2.COLOR_RGB2BGR)
                _, rgb_buffer = cv2.imencode('.jpg', bgr_frame, [cv2.IMWRITE_JPEG_QUALITY, 80])

                # Enviamos cada cosa por su tubería independiente
                socket_rgb.send(rgb_buffer.tobytes())
                socket_depth.send(depth_map.tobytes())

            except Exception as e:
                pass

            time.sleep(1.0 / 30.0)


def request_stop(signum, frame):
    global stopping
    stopping = True


def main():
    global mj_model, mj_data, viewer, elastic_band, band_attached_link, stopping

    parser = argparse.ArgumentParser(description="Run the G1 MuJoCo simulator.")
    parser.add_argument("--headless", action="store_true", help="Disable the viewer and camera streams.")
    parser.add_argument("--grasp-assist", action="store_true", help="Enable zip-tie capture and release.")
    parser.add_argument("--brida-fixed-frame", default="pelvis",
                        help="Wait for this TF frame before publishing the zip tie.")
    parser.add_argument("--scene", choices=["dex3", "zip_tie", "legacy"], default="dex3")
    parser.add_argument("--fixed-grasp", action="store_true",
                        help="Hold the zip tie rigidly by software (no finger physics, never released).")
    parser.add_argument("--hang", action="store_true",
                        help="Weld the pelvis to the world, as if the robot hung from a rigid harness.")
    parser.add_argument("--no-hand-joint-states", action="store_true",
                        help="Disable the Dex3 finger publisher on /joint_states.")
    args = parser.parse_args()
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    has_hands = args.scene != "legacy"
    scene_file = config.ROBOT_SCENE if has_hands else "scene.xml"
    scene_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), scene_file)
    zip_tie = None
    if args.scene == "zip_tie":
        from zip_tie import ZipTie

        zip_tie = ZipTie(scene_path, config.SIMULATE_DT, grasp_assist=args.grasp_assist, hang=args.hang,
                          fixed=args.fixed_grasp)
        mj_model = zip_tie.model
    elif args.hang:
        from hang import hung_model

        mj_model = hung_model(scene_path)
    else:
        mj_model = mujoco.MjModel.from_xml_path(scene_path)
    mj_model.opt.timestep = config.SIMULATE_DT
    mj_data = mujoco.MjData(mj_model)
    if zip_tie is not None:
        zip_tie.place_standing(mj_data)
    elif has_hands:
        place_dex3_standing()

    viewer = None
    if config.ENABLE_ELASTIC_BAND:
        elastic_band = ElasticBand()
        if config.ROBOT == "h1" or config.ROBOT == "g1":
            band_attached_link = mj_model.body("torso_link").id
        else:
            band_attached_link = mj_model.body("base_link").id
        if not args.headless:
            viewer = mujoco.viewer.launch_passive(
                mj_model, mj_data, key_callback=elastic_band.MujuocoKeyCallback
            )
    elif not args.headless:
        viewer = mujoco.viewer.launch_passive(mj_model, mj_data)

    time.sleep(0.2)

    workers = [Thread(target=ResetServerThread, args=(zip_tie, has_hands), daemon=True)]
    if viewer is not None:
        workers.extend([
            Thread(target=PhysicsViewerThread, daemon=True),
            Thread(target=VisionServerThread, daemon=True),
        ])
    for worker in workers:
        worker.start()

    zip_tie_publisher = None
    hand_publisher = None
    publish_hands = has_hands and not args.no_hand_joint_states
    ros_context = None
    tf_executor = None
    try:
        if (zip_tie is not None or publish_hands) and not stopping:
            import rclpy
            from rclpy.signals import SignalHandlerOptions

            ros_context = rclpy.Context()
            rclpy.init(context=ros_context, domain_id=config.DOMAIN_ID,
                       signal_handler_options=SignalHandlerOptions.NO)
            if zip_tie is not None:
                from zip_tie_ros import ZipTiePublisher

                zip_tie_publisher = ZipTiePublisher(zip_tie, ros_context, args.brida_fixed_frame)
                if zip_tie_publisher.tf_buffer is not None:
                    from rclpy.executors import SingleThreadedExecutor

                    tf_executor = SingleThreadedExecutor(context=ros_context)
                    tf_executor.add_node(zip_tie_publisher)
            if publish_hands:
                from hand_joint_states import HandJointStatePublisher

                hand_publisher = HandJointStatePublisher(mj_model, context=ros_context)
        if not stopping:
            SimulationThread(zip_tie_publisher, hand_publisher, has_hands, zip_tie, tf_executor)
    finally:
        stopping = True
        for worker in workers:
            worker.join(timeout=0.5)
        if viewer is not None:
            viewer.close()
        if tf_executor is not None:
            tf_executor.shutdown()
        for publisher in (zip_tie_publisher, hand_publisher):
            if publisher is not None:
                publisher.destroy_node()
        if ros_context is not None:
            ros_context.try_shutdown()


if __name__ == "__main__":
    main()
