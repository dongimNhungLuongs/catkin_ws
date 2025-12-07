#!/usr/bin/env python3
import cv2, numpy as np
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped
import tf2_ros
from tf.transformations import quaternion_from_matrix, quaternion_matrix

def order_corners(pts):
    # pts: (4,2) float32, trả về [TL, TR, BR, BL]
    s = pts.sum(axis=1)          # x+y
    d = np.diff(pts, axis=1)     # x-y
    tl = pts[np.argmin(s)]
    br = pts[np.argmax(s)]
    tr = pts[np.argmin(d)]
    bl = pts[np.argmax(d)]
    return np.array([tl,tr,br,bl], dtype=np.float32)

def is_good_quad(cnt, min_area=3000, right_angle_tol=np.deg2rad(20)):
    if cv2.contourArea(cnt) < min_area: return False
    peri = cv2.arcLength(cnt, True)
    approx = cv2.approxPolyDP(cnt, 0.02*peri, True)
    if len(approx) != 4: return False
    if not cv2.isContourConvex(approx): return False
    # kiểm tra góc xấp xỉ 90°
    pts = approx.reshape(-1,2).astype(np.float32)
    v = np.roll(pts, -1, axis=0) - pts
    angs = []
    for i in range(4):
        a = v[i] / (np.linalg.norm(v[i])+1e-9)
        b = v[(i-1)%4] / (np.linalg.norm(v[(i-1)%4])+1e-9)
        cosang = np.clip(np.dot(a,b), -1, 1)
        ang = np.arccos(cosang)
        angs.append(ang)
    return all(abs(ang - np.pi/2) < right_angle_tol for ang in angs)

def rvec_tvec_to_pose(rvec, tvec, frame_id):
    R, _ = cv2.Rodrigues(rvec)
    T = np.eye(4); T[:3,:3] = R; T[:3,3] = tvec.reshape(3)
    q = quaternion_from_matrix(T)  # (x,y,z,w)
    ps = PoseStamped()
    ps.header.stamp = rospy.Time.now()
    ps.header.frame_id = frame_id
    ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = tvec.flatten().tolist()
    ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = q
    return ps, T

class RectPoseNode:
    def __init__(self):
        self.image_topic = rospy.get_param("~image_topic", "/camera/image_rect")  # ưu tiên ảnh đã rectify
        self.camera_info_topic = rospy.get_param("~camera_info_topic", "/camera/camera_info")
        self.frame_cam = rospy.get_param("~camera_frame", "camera_optical_frame")
        self.world_frame = rospy.get_param("~world_frame", "world")
        self.rect_w = float(rospy.get_param("~rect_width_m", 0.20))   # chỉnh theo vật thật
        self.rect_h = float(rospy.get_param("~rect_height_m", 0.20))  # vuông mặc định 20cm
        self.min_area = int(rospy.get_param("~min_area_px", 5000))

        self.K = None; self.D = None
        self.bridge = CvBridge()

        self.sub_info = rospy.Subscriber(self.camera_info_topic, CameraInfo, self.cb_info, queue_size=1)
        self.sub_img  = rospy.Subscriber(self.image_topic, Image, self.cb_img, queue_size=1)
        self.pub_pose_cam   = rospy.Publisher("/rect_pose_camera", PoseStamped, queue_size=10)
        self.pub_pose_world = rospy.Publisher("/rect_pose_world", PoseStamped, queue_size=10)
        self.pub_dbg = rospy.Publisher("/rect_debug_image", Image, queue_size=1)

        self.tfbuf = tf2_ros.Buffer(rospy.Duration(10.0))
        self.tflis = tf2_ros.TransformListener(self.tfbuf)

        # 3D điểm góc theo kích thước thật (trung tâm tại gốc vật)
        self.obj_pts = np.array([
            [-self.rect_w/2, -self.rect_h/2, 0],
            [ self.rect_w/2, -self.rect_h/2, 0],
            [ self.rect_w/2,  self.rect_h/2, 0],
            [-self.rect_w/2,  self.rect_h/2, 0],
        ], dtype=np.float32)

    def cb_info(self, msg: CameraInfo):
        self.K = np.array(msg.K, dtype=np.float64).reshape(3,3)
        self.D = np.array(msg.D, dtype=np.float64).reshape(-1,)

    def cb_img(self, msg: Image):
        if self.K is None:
            rospy.logwarn_throttle(2.0, "Waiting for CameraInfo...")
            return
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (5,5), 1.5)
        edges = cv2.Canny(gray, 60, 150)
        edges = cv2.dilate(edges, np.ones((3,3),np.uint8), iterations=1)

        contours, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        best = None; best_area = 0
        for cnt in contours:
            if not is_good_quad(cnt, min_area=self.min_area): continue
            a = cv2.contourArea(cnt)
            if a > best_area:
                best = cnt; best_area = a

        if best is None:
            # publish debug image
            self.pub_dbg.publish(self.bridge.cv2_to_imgmsg(img, encoding="bgr8"))
            return

        approx = cv2.approxPolyDP(best, 0.02*cv2.arcLength(best, True), True)
        corners = approx.reshape(-1,2).astype(np.float32)
        corners = order_corners(corners)

        # solvePnP (ảnh đã rectify => D~0; vẫn truyền D nếu còn méo)
        ok, rvec, tvec = cv2.solvePnP(self.obj_pts, corners, self.K, None, flags=cv2.SOLVEPNP_ITERATIVE)
        if not ok:
            self.pub_dbg.publish(self.bridge.cv2_to_imgmsg(img, encoding="bgr8"))
            return

        # Pose trong camera_optical_frame
        pose_cam, T_cam_obj = rvec_tvec_to_pose(rvec, tvec, self.frame_cam)
        pose_cam.header.stamp = msg.header.stamp
        self.pub_pose_cam.publish(pose_cam)

        # vẽ debug
        dbg = img.copy()
        for i in range(4):
            p1 = tuple(map(int, corners[i])); p2 = tuple(map(int, corners[(i+1)%4]))
            cv2.line(dbg, p1, p2, (0,255,0), 2)
        cX, cY = corners.mean(axis=0).astype(int)
        cv2.circle(dbg, (cX,cY), 5, (0,0,255), -1)
        txt = "Z=%.3fm" % (tvec[2]/1.0)
        cv2.putText(dbg, txt, (cX+8, cY-8), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0,0,255), 2)
        self.pub_dbg.publish(self.bridge.cv2_to_imgmsg(dbg, encoding="bgr8"))

        # chuyển sang world nếu có TF world<-camera_optical_frame
        try:
            tf_wc = self.tfbuf.lookup_transform(self.world_frame, self.frame_cam, rospy.Time(0), rospy.Duration(0.05))
            # tf_wc: world <- camera
            t_wc = np.array([tf_wc.transform.translation.x,
                             tf_wc.transform.translation.y,
                             tf_wc.transform.translation.z])
            q_wc = [tf_wc.transform.rotation.x,
                    tf_wc.transform.rotation.y,
                    tf_wc.transform.rotation.z,
                    tf_wc.transform.rotation.w]
            R_wc = quaternion_matrix(q_wc)[:3,:3]

            R_co = T_cam_obj[:3,:3]
            t_co = T_cam_obj[:3,3]
            R_wo = R_wc.dot(R_co)
            t_wo = R_wc.dot(t_co) + t_wc

            T_wo = np.eye(4); T_wo[:3,:3] = R_wo; T_wo[:3,3] = t_wo
            q_wo = quaternion_from_matrix(T_wo)

            psw = PoseStamped()
            psw.header.stamp = msg.header.stamp
            psw.header.frame_id = self.world_frame
            psw.pose.position.x, psw.pose.position.y, psw.pose.position.z = t_wo.tolist()
            psw.pose.orientation.x, psw.pose.orientation.y, psw.pose.orientation.z, psw.pose.orientation.w = q_wo
            self.pub_pose_world.publish(psw)
        except Exception as e:
            rospy.logwarn_throttle(2.0, "No TF world<-camera: %s", str(e))

if __name__ == "__main__":
    rospy.init_node("rect_pose_node")
    RectPoseNode()
    rospy.spin()
