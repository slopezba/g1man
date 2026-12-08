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


locker = threading.Lock()
stopping = False


def ResetServerThread(zip_tie):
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


def SimulationThread(zip_tie_publisher):
    global mj_data, mj_model

    config.initialize_dds()
    unitree = UnitreeSdk2Bridge(mj_model, mj_data)

    if config.USE_JOYSTICK:
        unitree.SetupJoystick(device_id=0, js_type=config.JOYSTICK_TYPE)
    if config.PRINT_SCENE_INFORMATION:
        unitree.PrintSceneInformation()

    next_publication = 0.0
    while not stopping and (viewer is None or viewer.is_running()):
        step_start = time.perf_counter()

        with locker:
            if config.ENABLE_ELASTIC_BAND:
                if elastic_band.enable:
                    mj_data.xfrc_applied[band_attached_link, :3] = elastic_band.Advance(
                        mj_data.qpos[:3], mj_data.qvel[:3]
                    )
            # Keep the fitted standing pose until FastSAC has read LowState
            # and sent its first motor command.
            if zip_tie_publisher is None or unitree.received_low_cmd:
                mujoco.mj_step(mj_model, mj_data)
            if zip_tie_publisher is not None and step_start >= next_publication:
                zip_tie_publisher.publish_geometry(mj_model, mj_data)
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
    parser.add_argument("--scene", choices=["default", "zip_tie"], default="default")
    args = parser.parse_args()
    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)

    scene_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), config.ROBOT_SCENE)
    zip_tie = None
    if args.scene == "zip_tie":
        from zip_tie import ZipTie

        zip_tie = ZipTie(scene_path, config.SIMULATE_DT)
        mj_model = zip_tie.model
    else:
        mj_model = mujoco.MjModel.from_xml_path(scene_path)
    mj_data = mujoco.MjData(mj_model)
    if zip_tie is not None:
        zip_tie.place_standing(mj_data)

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

    mj_model.opt.timestep = config.SIMULATE_DT

    time.sleep(0.2)

    workers = [Thread(target=ResetServerThread, args=(zip_tie,), daemon=True)]
    if viewer is not None:
        workers.extend([
            Thread(target=PhysicsViewerThread, daemon=True),
            Thread(target=VisionServerThread, daemon=True),
        ])
    for worker in workers:
        worker.start()

    publisher = None
    ros_context = None
    try:
        if zip_tie is not None and not stopping:
            import rclpy
            from rclpy.signals import SignalHandlerOptions
            from zip_tie_ros import ZipTiePublisher

            ros_context = rclpy.Context()
            rclpy.init(context=ros_context, domain_id=config.DOMAIN_ID,
                       signal_handler_options=SignalHandlerOptions.NO)
            publisher = ZipTiePublisher(zip_tie, context=ros_context)
        if not stopping:
            SimulationThread(publisher)
    finally:
        stopping = True
        for worker in workers:
            worker.join(timeout=0.5)
        if viewer is not None:
            viewer.close()
        if publisher is not None:
            publisher.destroy_node()
        if ros_context is not None:
            ros_context.try_shutdown()


if __name__ == "__main__":
    main()
