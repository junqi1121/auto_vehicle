#!/home/paper/anaconda3/envs/yolo/bin/python  
# -*- coding: utf-8 -*-


import os
import cv2
import torch
import rospy
import numpy as np
from time import time
from ultralytics import YOLO

from std_msgs.msg import Header
from sensor_msgs.msg import Image, CompressedImage
from yolov8_ros_msgs.msg import BoundingBox, BoundingBoxes

# Jetson 上的推荐设置
torch.backends.cudnn.benchmark = True
try:
    torch.set_float32_matmul_precision('high')
except Exception:
    pass


def is_engine_path(p):
    return str(p).lower().endswith('.engine')


class Yolo_Dect:
    def __init__(self):
        # ====== ROS 参数 ======
        # Orbbec 336L 常见彩色流话题（若不同，请在 launch 里覆盖 image_topic）
        weight_path = rospy.get_param('~weight_path', '/home/paper/models/yolov8n.pt')
        image_topic = rospy.get_param('~image_topic', '/orbbec/color/image_raw')
        pub_topic   = rospy.get_param('~pub_topic', '/yolov8/BoundingBoxes')
        self.camera_frame = rospy.get_param('~camera_frame', 'camera_color_optical_frame')
        self.conf    = float(rospy.get_param('~conf', 0.5))

        # 优化/功能开关
        self.target_width  = int(rospy.get_param('~target_width', 640))   # <=0 使用原图宽
        self.use_fp16      = bool(rospy.get_param('~use_fp16', True))     # FP16（仅 CUDA）
        self.use_tensorrt  = bool(rospy.get_param('~use_tensorrt', False))# 首启导出 TRT 引擎
        self.visualize     = bool(rospy.get_param('~visualize', False))   # 发布可视化图像
        self.subscribe_compressed = bool(rospy.get_param('~subscribe_compressed', False)) # 订阅 /compressed
        self.task = rospy.get_param('~task', 'detect')  # detect/segment/classify/pose/obb

        # 设备
        self.device = 'cuda:0' if torch.cuda.is_available() else 'cpu'
        if self.device.startswith('cuda'):
            rospy.loginfo(f"CUDA 可用 - 使用 GPU: {torch.cuda.get_device_name(0)}")
        else:
            rospy.logwarn("CUDA 不可用 - 回退到 CPU")

        # ====== 加载模型 / TensorRT ======
        self.is_engine = is_engine_path(weight_path)
        try:
            self.model = YOLO(weight_path)

            # 在线导出 TRT（如果权重是 .pt 且要求 TensorRT）
            if (self.use_tensorrt and (not self.is_engine) and self.device.startswith('cuda')):
                rospy.loginfo("导出 TensorRT 引擎中（half 按 use_fp16 设置）...")
                # 如果没有指定 target_width，给出一个合理默认
                imgsz_for_export = self.target_width if self.target_width > 0 else 640
                engine_path = os.path.splitext(weight_path)[0] + '.engine'
                self.model.export(format='engine', device=0, half=self.use_fp16, imgsz=imgsz_for_export)
                self.model = YOLO(engine_path)
                self.is_engine = True
                rospy.loginfo(f"已切换为 TensorRT 引擎: {engine_path}")

            # PyTorch (.pt) 情况：尝试 fuse + FP16
            if not self.is_engine:
                try:
                    self.model.fuse()
                except Exception:
                    pass
                if self.device.startswith('cuda') and self.use_fp16:
                    try:
                        # 有些版本必须操作底层 .model
                        self.model.model.half()
                    except Exception:
                        pass

            # 预热（一次）
            self._warmup()

            rospy.loginfo(f"模型加载成功: {weight_path}  (Engine={self.is_engine}, FP16={self.use_fp16})")
        except Exception as e:
            rospy.logerr(f"模型加载失败: {e}")
            raise

        self.getImageStatus = False
        self.last_time = time()
        self.frame_count = 0
        self.fps = 0

        # 订阅（raw 或 compressed）
        if self.subscribe_compressed:
            self.color_sub = rospy.Subscriber(image_topic, CompressedImage, self.image_callback_compressed,
                                              queue_size=1, buff_size=52428800)
            rospy.loginfo(f"订阅压缩图像: {image_topic}")
        else:
            self.color_sub = rospy.Subscriber(image_topic, Image, self.image_callback_raw,
                                              queue_size=1, buff_size=52428800)
            rospy.loginfo(f"订阅原始图像: {image_topic}")

        # 发布
        self.position_pub = rospy.Publisher(pub_topic, BoundingBoxes, queue_size=1)
        self.image_pub    = rospy.Publisher('/yolov8/detection_image', Image, queue_size=1)

        # 等待首帧
        while not rospy.is_shutdown() and not self.getImageStatus:
            rospy.loginfo("等待图像数据...")
            rospy.sleep(1)

    # ---------- 预热 ----------
    def _warmup(self):
        try:
            # 以 640 宽的比例创建一张 dummy 图像，避免首帧慢
            w = self.target_width if self.target_width > 0 else 640
            h = int(w * 3 / 5)  # 近似 16:9/3:5 均可
            h, w = self._align_to_stride(h, w)
            dummy = np.zeros((h, w, 3), dtype=np.uint8)
            _ = self._infer(cv2.cvtColor(dummy, cv2.COLOR_BGR2RGB), h, w)
        except Exception as e:
            rospy.logwarn(f"预热失败（可忽略）: {e}")

    # ---------- stride 对齐 ----------
    def _align_to_stride(self, h, w, stride=None):
        if stride is None:
            # 读取模型 stride（默认 32）
            try:
                stride = int(getattr(getattr(self.model, 'model', None), 'stride', torch.tensor([32])).max().item())
            except Exception:
                stride = 32
        h2 = int(np.ceil(h / float(stride)) * stride)
        w2 = int(np.ceil(w / float(stride)) * stride)
        return h2, w2

    # ---------- 统一推理接口（engine/pt 均用 predict） ----------
    def _infer(self, rgb_image, proc_h, proc_w):
        return self.model.predict(
            rgb_image,
            imgsz=(proc_h, proc_w),
            device=0 if self.device.startswith('cuda') else 'cpu',
            conf=self.conf,
            half=self.use_fp16 if self.device.startswith('cuda') else False,
            verbose=False,
            stream=False,
            task=self.task
        )

    # ---------- CompressedImage 回调 ----------
    def image_callback_compressed(self, msg: CompressedImage):
        try:
            start_time = time()
            np_arr = np.frombuffer(msg.data, np.uint8)
            color_bgr = cv2.imdecode(np_arr, cv2.IMREAD_COLOR)
            if color_bgr is None:
                rospy.logwarn("解码压缩图像失败")
                return
            header = msg.header if hasattr(msg, 'header') else Header()
            self._handle_frame(color_bgr, header)
            self._update_fps_and_log(start_time)
        except Exception as e:
            rospy.logerr(f"图像处理错误(compressed): {e}")

    # ---------- 原始 Image 回调 ----------
    def image_callback_raw(self, image: Image):
        try:
            start_time = time()
            color_bgr = np.frombuffer(image.data, dtype=np.uint8).reshape(image.height, image.width, -1)
            if color_bgr.shape[2] == 1:
                color_bgr = cv2.cvtColor(color_bgr, cv2.COLOR_GRAY2BGR)
            self._handle_frame(color_bgr, image.header)
            self._update_fps_and_log(start_time)
        except Exception as e:
            rospy.logerr(f"图像处理错误(raw): {e}")

    # ---------- 处理一帧 ----------
    def _handle_frame(self, color_bgr: np.ndarray, header: Header):
        self.getImageStatus = True

        orig_h, orig_w = color_bgr.shape[:2]

        # 尺寸策略：以 target_width 等比缩放，否则用原尺寸
        if self.target_width > 0 and self.target_width < orig_w:
            scale = float(self.target_width) / float(orig_w)
            proc_w = int(self.target_width)
            proc_h = int(orig_h * scale)
        else:
            proc_w = int(orig_w)
            proc_h = int(orig_h)

        # 对齐到 stride 的倍数，避免 Ultralytics 的 imgsz 警告
        proc_h, proc_w = self._align_to_stride(proc_h, proc_w, stride=None)

        # resize 到处理尺寸
        resized_bgr = cv2.resize(color_bgr, (proc_w, proc_h), interpolation=cv2.INTER_LINEAR)
        rgb_image = cv2.cvtColor(resized_bgr, cv2.COLOR_BGR2RGB)

        # 推理
        results = self._infer(rgb_image, proc_h, proc_w)

        # 发布检测框
        self._publish_boxes(results, orig_h, orig_w, proc_h, proc_w, header)

        # 可视化（可选）
        if self.visualize:
            self._visualize_and_publish(results, orig_h, orig_w, proc_h, proc_w, header)

    def _update_fps_and_log(self, start_time):
        self.frame_count += 1
        now = time()
        if now - self.last_time >= 2.0:
            self.fps = self.frame_count / (now - self.last_time)
            rospy.loginfo(f"实际处理FPS: {self.fps:.1f}")
            self.frame_count = 0
            self.last_time = now

        process_time_ms = (time() - start_time) * 1000.0
        rospy.logdebug(f"单帧处理时间: {process_time_ms:.1f}ms")

    # ---------- 发布检测框 ----------
    def _publish_boxes(self, results, orig_h, orig_w, proc_h, proc_w, header):
        try:
            width_scale  = float(orig_w) / float(proc_w)
            height_scale = float(orig_h) / float(proc_h)

            boxes_msg = BoundingBoxes()
            boxes_msg.header = header
            boxes_msg.image_header = header

            r = results[0]
            if not hasattr(r, 'boxes') or r.boxes is None:
                self.position_pub.publish(boxes_msg)
                return

            names = getattr(r, 'names', {})
            for box in r.boxes:
                bb = BoundingBox()
                xyxy = box.xyxy[0].detach().float().cpu().numpy()  # xmin,ymin,xmax,ymax
                xmin, ymin, xmax, ymax = xyxy.tolist()

                bb.xmin = int(xmin * width_scale)
                bb.ymin = int(ymin * height_scale)
                bb.xmax = int(xmax * width_scale)
                bb.ymax = int(ymax * height_scale)

                cls_id = int(box.cls.item()) if hasattr(box, 'cls') else 0
                bb.Class = names.get(cls_id, str(cls_id))
                bb.probability = float(box.conf.item()) if hasattr(box, 'conf') else 0.0

                boxes_msg.bounding_boxes.append(bb)

            self.position_pub.publish(boxes_msg)
        except Exception as e:
            rospy.logerr(f"结果处理错误: {e}")

    # ---------- 可视化 ----------
    def _visualize_and_publish(self, results, orig_h, orig_w, proc_h, proc_w, header):
        try:
            vis = results[0].plot()  # BGR
            if (proc_w != orig_w) or (proc_h != orig_h):
                vis = cv2.resize(vis, (orig_w, orig_h), interpolation=cv2.INTER_LINEAR)
            cv2.putText(vis, f'FPS: {int(self.fps)}', (20, 50),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
            self._publish_image(vis, orig_h, orig_w, header)
        except Exception as e:
            rospy.logwarn(f"可视化处理错误: {e}")

    def _publish_image(self, img_bgr, h, w, header):
        try:
            msg = Image()
            msg.header = header
            msg.header.frame_id = self.camera_frame
            msg.height = h
            msg.width = w
            msg.encoding = 'bgr8'
            msg.data = np.ascontiguousarray(img_bgr).tobytes()
            msg.step = w * 3
            self.image_pub.publish(msg)
        except Exception as e:
            rospy.logerr(f"图像发布错误: {e}")


def main():
    rospy.init_node('yolov8_ros', anonymous=True)
    rospy.loginfo("YOLOv8 ROS (Jetson-Orbbec336L Optimized) 启动")
    try:
        if torch.cuda.is_available():
            rospy.loginfo(f"CUDA 可用 - GPU: {torch.cuda.get_device_name(0)}")
        else:
            rospy.loginfo("CUDA 不可用 - 使用 CPU")

        _ = Yolo_Dect()
        rospy.spin()
    except rospy.ROSInterruptException:
        rospy.loginfo("节点关闭")
    except Exception as e:
        rospy.logerr(f"节点运行错误: {e}")
    finally:
        if torch.cuda.is_available():
            torch.cuda.empty_cache()
        rospy.loginfo("资源已释放")


if __name__ == "__main__":
    main()
