#!/usr/bin/env python3
"""Nodo de detección YOLO sobre la cámara del dron.

Se suscribe a la imagen que publica el simulador (Unreal + Cosys-AirSim vía
`airsim_node`, remapeada a `/camera` en launch_sim_unreal.sh), corre YOLO y
publica:

  /yolo/image_annotated             sensor_msgs/Image        <- panel Image de Foxglove
  /yolo/image_annotated/compressed  sensor_msgs/CompressedImage
  /yolo/detections                  vision_msgs/Detection2DArray
  /yolo/detected_classes            std_msgs/String (JSON, cómodo para Raw Messages)

El nodo es agnóstico al simulador: mientras algo publique un sensor_msgs/Image
en `image_topic`, funciona igual con Gazebo, con Unreal o con un rosbag.
"""
import json
import time

import numpy as np
import rclpy
from cv_bridge import CvBridge
from rcl_interfaces.msg import ParameterDescriptor, ParameterType
from rclpy.exceptions import ParameterUninitializedException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import String
from vision_msgs.msg import (
    BoundingBox2D,
    Detection2D,
    Detection2DArray,
    ObjectHypothesisWithPose,
)

import cv2


class YoloDetector(Node):
    def __init__(self):
        super().__init__('yolo_detector')

        # --- Parámetros -----------------------------------------------------
        self.declare_parameter('image_topic', '/camera')
        self.declare_parameter('model', 'yolov8n.pt')
        self.declare_parameter('device', 'auto')        # auto | cpu | cuda:0
        self.declare_parameter('imgsz', 640)
        self.declare_parameter('conf', 0.35)
        self.declare_parameter('iou', 0.45)
        self.declare_parameter('half', True)            # fp16, sólo aplica en GPU
        # El tipo va explícito: una lista vacía sola se infiere como BYTE_ARRAY
        # y después rechaza los enteros del YAML.
        self.declare_parameter(
            'classes', [],                              # ids COCO; vacío = todas
            ParameterDescriptor(type=ParameterType.PARAMETER_INTEGER_ARRAY))
        self.declare_parameter('max_rate_hz', 10.0)     # 0 = procesar todos los frames
        self.declare_parameter('publish_annotated', True)
        self.declare_parameter('publish_compressed', True)
        self.declare_parameter('jpeg_quality', 80)
        self.declare_parameter('log_period_sec', 5.0)   # 0 = no loguear estadísticas

        self.image_topic = self.get_parameter('image_topic').value
        self.conf = float(self.get_parameter('conf').value)
        self.iou = float(self.get_parameter('iou').value)
        self.imgsz = int(self.get_parameter('imgsz').value)
        self.classes = self._get_classes()
        self.publish_annotated = bool(self.get_parameter('publish_annotated').value)
        self.publish_compressed = bool(self.get_parameter('publish_compressed').value)
        self.jpeg_quality = int(self.get_parameter('jpeg_quality').value)

        # El 0.9 evita aliasing: con la cámara a ~10 Hz y un período mínimo de
        # exactamente 100 ms, el jitter hace que un frame de cada dos llegue
        # unos milisegundos "temprano" y se descarte, dejando la inferencia en
        # la mitad de la tasa pedida. El 10% de margen la deja estable.
        max_rate = float(self.get_parameter('max_rate_hz').value)
        self.min_period = 0.9 / max_rate if max_rate > 0.0 else 0.0
        self.log_period = float(self.get_parameter('log_period_sec').value)

        # --- Modelo ---------------------------------------------------------
        # El import va acá y no arriba a propósito: si ultralytics/torch no
        # están instalados, queremos un mensaje claro y no un ImportError seco
        # al arrancar el ejecutable.
        try:
            from ultralytics import YOLO
        except ImportError:
            self.get_logger().fatal(
                'Falta ultralytics. Instalalo con:\n'
                '  pip install --break-system-packages ultralytics\n'
                'Ver docs/yolo-deteccion.md')
            raise

        self.device = self._resolve_device(self.get_parameter('device').value)
        self.quant_kwargs = self._resolve_quantization(
            bool(self.get_parameter('half').value) and self.device != 'cpu')

        model_path = self.get_parameter('model').value
        self.get_logger().info(f'Cargando modelo YOLO "{model_path}" en {self.device}...')
        self.model = YOLO(model_path)
        # Según el modelo, ultralytics expone names como dict {id: nombre} o
        # como lista; normalizamos a dict para indexar siempre igual.
        names = self.model.names
        self.names = dict(enumerate(names)) if isinstance(names, (list, tuple)) else names
        self.get_logger().info(f'Modelo listo: {len(self.names)} clases.')

        # --- Pub / Sub ------------------------------------------------------
        # BEST_EFFORT + depth 1: si la inferencia tarda más que el período de
        # la cámara, preferimos perder frames viejos antes que acumular lag.
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.bridge = CvBridge()

        self.pub_det = self.create_publisher(Detection2DArray, '/yolo/detections', 10)
        self.pub_classes = self.create_publisher(String, '/yolo/detected_classes', 10)
        self.pub_img = (
            self.create_publisher(Image, '/yolo/image_annotated', sensor_qos)
            if self.publish_annotated else None)
        self.pub_jpg = (
            self.create_publisher(
                CompressedImage, '/yolo/image_annotated/compressed', sensor_qos)
            if self.publish_compressed else None)

        self.sub = self.create_subscription(
            Image, self.image_topic, self.image_callback, sensor_qos)

        # --- Estado de estadísticas -----------------------------------------
        self._last_infer = 0.0
        self._frames_in = 0
        self._frames_done = 0
        self._infer_time = 0.0
        self._last_log = time.monotonic()

        self.get_logger().info(
            f'yolo_detector iniciado, esperando imágenes en {self.image_topic}...')

    # ------------------------------------------------------------------ utils
    def _get_classes(self):
        """Lista de ids de clase a detectar, o None para todas.

        Una lista vacía en el YAML llega como override SIN TIPO: rclpy deja el
        parámetro declarado pero *no inicializado*, y `get_parameter()` levanta
        ParameterUninitializedException en vez de devolver []. Por eso no
        alcanza con leerlo derecho.
        """
        try:
            value = self.get_parameter('classes').value
        except ParameterUninitializedException:
            value = None
        return [int(c) for c in value] if value else None

    @staticmethod
    def _resolve_quantization(want_fp16: bool) -> dict:
        """kwargs de fp16 para predict(), según la versión de ultralytics.

        Hasta la 8.3 el parámetro era `half=True`; desde la 8.4 es
        `quantize='fp16'` y pasar `half` imprime un warning de deprecación en
        CADA frame, que inunda el log.
        """
        if not want_fp16:
            return {}
        from ultralytics.utils import DEFAULT_CFG_DICT
        return {'quantize': 'fp16'} if 'quantize' in DEFAULT_CFG_DICT else {'half': True}

    def _resolve_device(self, requested: str) -> str:
        """'auto' -> cuda:0 si hay GPU visible, cpu si no."""
        if requested != 'auto':
            return requested
        try:
            import torch
            if torch.cuda.is_available():
                return 'cuda:0'
        except ImportError:
            pass
        self.get_logger().warn(
            'Sin GPU disponible para torch: se corre en CPU (bastante más lento). '
            'En WSL2 hace falta el driver NVIDIA de Windows + torch con CUDA.')
        return 'cpu'

    @staticmethod
    def _class_color(class_id: int):
        """Color estable por clase, para que no cambie entre frames."""
        rng = np.random.default_rng(class_id * 9781 + 17)
        return tuple(int(c) for c in rng.integers(60, 256, size=3))

    # --------------------------------------------------------------- callback
    def image_callback(self, msg: Image):
        self._frames_in += 1

        now = time.monotonic()
        if self.min_period and (now - self._last_infer) < self.min_period:
            return
        self._last_infer = now

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as exc:                      # encoding raro del sim
            self.get_logger().error(f'No se pudo convertir la imagen: {exc}')
            return

        t0 = time.monotonic()
        results = self.model.predict(
            frame,
            imgsz=self.imgsz,
            conf=self.conf,
            iou=self.iou,
            classes=self.classes,
            device=self.device,
            verbose=False,
            **self.quant_kwargs,
        )[0]
        self._infer_time += time.monotonic() - t0
        self._frames_done += 1

        self._publish_detections(msg, results)
        if self.pub_img or self.pub_jpg:
            self._publish_annotated(msg, frame, results)
        self._log_stats()

    # ------------------------------------------------------------ publicación
    def _publish_detections(self, src: Image, results):
        out = Detection2DArray()
        out.header = src.header

        classes_seen = []
        for box in results.boxes:
            x1, y1, x2, y2 = (float(v) for v in box.xyxy[0].tolist())
            class_id = int(box.cls[0])
            score = float(box.conf[0])
            label = self.names.get(class_id, str(class_id))
            classes_seen.append({'class': label, 'score': round(score, 3)})

            det = Detection2D()
            det.header = src.header
            det.id = label

            bbox = BoundingBox2D()
            bbox.center.position.x = (x1 + x2) / 2.0
            bbox.center.position.y = (y1 + y2) / 2.0
            bbox.center.theta = 0.0
            bbox.size_x = x2 - x1
            bbox.size_y = y2 - y1
            det.bbox = bbox

            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id = label
            hyp.hypothesis.score = score
            det.results.append(hyp)

            out.detections.append(det)

        self.pub_det.publish(out)

        summary = String()
        summary.data = json.dumps({'count': len(classes_seen), 'objects': classes_seen})
        self.pub_classes.publish(summary)

    def _publish_annotated(self, src: Image, frame, results):
        annotated = frame.copy()
        for box in results.boxes:
            x1, y1, x2, y2 = (int(v) for v in box.xyxy[0].tolist())
            class_id = int(box.cls[0])
            color = self._class_color(class_id)
            label = f'{self.names.get(class_id, class_id)} {float(box.conf[0]):.2f}'

            cv2.rectangle(annotated, (x1, y1), (x2, y2), color, 2)
            (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
            cv2.rectangle(annotated, (x1, y1 - th - 6), (x1 + tw + 4, y1), color, -1)
            cv2.putText(annotated, label, (x1 + 2, y1 - 4),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1, cv2.LINE_AA)

        if self.pub_img:
            img_msg = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
            img_msg.header = src.header
            self.pub_img.publish(img_msg)

        if self.pub_jpg:
            ok, buf = cv2.imencode(
                '.jpg', annotated, [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality])
            if ok:
                jpg = CompressedImage()
                jpg.header = src.header
                jpg.format = 'jpeg'
                jpg.data = buf.tobytes()
                self.pub_jpg.publish(jpg)

    def _log_stats(self):
        if not self.log_period:
            return
        now = time.monotonic()
        elapsed = now - self._last_log
        if elapsed < self.log_period:
            return

        avg_ms = 1000.0 * self._infer_time / max(self._frames_done, 1)
        self.get_logger().info(
            f'cámara {self._frames_in / elapsed:.1f} Hz | '
            f'inferencia {self._frames_done / elapsed:.1f} Hz | '
            f'{avg_ms:.0f} ms/frame ({self.device})')
        self._frames_in = self._frames_done = 0
        self._infer_time = 0.0
        self._last_log = now


def main(args=None):
    rclpy.init(args=args)
    node = YoloDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
