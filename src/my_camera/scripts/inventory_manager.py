#!/usr/bin/env python3
import os, json, rospy, threading
from std_msgs.msg import String

# Tối đa 2 hàng (khu vực), 3 cột (loại hàng)
MAX_ROWS, MAX_COLS = 2, 3

def bin_id(row, col):  # 1..6
    return row*MAX_COLS + col + 1

class InventoryManager:
    """
    Cấu trúc DB (JSON):
    {
      "row_map": {"HN":0, "HCM":1},
      "col_map": {"EL":0, "GD":1, "IE":2},
      "bins":[
         {"row":0,"col":0,"key":"HN|EL","items":["HN-EL-0001","HN-EL-0002"]},
         ...
      ]
    }
    """
    def __init__(self):
        self.save_path = rospy.get_param("~db_path",
                         os.path.expanduser("~/catkin_ws/src/my_camera/db/inventory.json"))
        os.makedirs(os.path.dirname(self.save_path), exist_ok=True)

        self.state = {"row_map":{}, "col_map":{}, "bins":[]}
        self.lock = threading.Lock()
        self.load()

        rospy.Subscriber("/inventory/ingest_code", String, self.cb_ingest, queue_size=20)
        rospy.Subscriber("/inventory/request_export", String, self.cb_request, queue_size=10)

        self.pub_ingest  = rospy.Publisher("/inventory/ingest_result", String, queue_size=20)
        self.pub_export  = rospy.Publisher("/inventory/export_response", String, queue_size=10)
        self.pub_state   = rospy.Publisher("/inventory/state", String, queue_size=1, latch=True)

        # xuất state initial
        self.publish_state()

    # ---------- IO ----------
    def load(self):
        if os.path.isfile(self.save_path):
            try:
                with open(self.save_path,"r") as f: self.state = json.load(f)
            except Exception as e:
                rospy.logwarn("Load DB fail: %s, create new.", e)
                self.state = {"row_map":{}, "col_map":{}, "bins":[]}

    def save(self):
        tmp = self.save_path + ".tmp"
        with open(tmp,"w") as f: json.dump(self.state, f, ensure_ascii=False, indent=2)
        os.replace(tmp, self.save_path)

    def publish_state(self):
        self.pub_state.publish(String(json.dumps(self.state, ensure_ascii=False)))

    # ---------- Helpers ----------
    def ensure_slot(self, xx, yy):
        """Trả về (row,col) đã tồn tại hoặc gán mới. Raise nếu hết chỗ."""
        rm = self.state["row_map"]; cm = self.state["col_map"]
        # row
        if xx in rm:
            r = rm[xx]
        else:
            if len(rm) >= MAX_ROWS:
                raise ValueError("Hết số hàng (khu vực).")
            r = sorted(set(range(MAX_ROWS)) - set(rm.values()))[0]
            rm[xx] = r
        # col
        if yy in cm:
            c = cm[yy]
        else:
            if len(cm) >= MAX_COLS:
                raise ValueError("Hết số cột (loại hàng).")
            c = sorted(set(range(MAX_COLS)) - set(cm.values()))[0]
            cm[yy] = c
        # tìm/khởi tạo bin
        key = f"{r}|{c}"
        for b in self.state["bins"]:
            if b["row"]==r and b["col"]==c:
                return r,c,b
        b = {"row":r, "col":c, "key":f"{xx}|{yy}", "items":[]}
        self.state["bins"].append(b)
        return r,c,b

    def find_bin_by_xy(self, xx, yy):
        rm, cm = self.state["row_map"], self.state["col_map"]
        if xx not in rm or yy not in cm: return None
        r, c = rm[xx], cm[yy]
        for b in self.state["bins"]:
            if b["row"]==r and b["col"]==c: return b
        return None

    # ---------- Callbacks ----------
    def cb_ingest(self, msg: String):
        code = msg.data.strip()
        parts = code.split("-")
        res = {"ok":False, "code":code, "msg":"", "bin_id":None, "row":None, "col":None}
        if len(parts)!=3:
            res["msg"]="Mã không đúng định dạng xx-yy-zz"; self.pub_ingest.publish(String(json.dumps(res))); return
        xx, yy, zz = parts[0].strip(), parts[1].strip(), parts[2].strip()

        with self.lock:
            try:
                r,c,binref = self.ensure_slot(xx, yy)
                # chống trùng ID trong bin
                if code in binref["items"]:
                    res.update({"ok":True,"msg":"Đã tồn tại (bỏ qua thêm)","bin_id":bin_id(r,c),"row":r,"col":c})
                else:
                    binref["items"].append(code)
                    res.update({"ok":True,"msg":"Đã thêm vào kho","bin_id":bin_id(r,c),"row":r,"col":c})
                # cập nhật key hiển thị (xx|yy)
                binref["key"] = f"{xx}|{yy}"
                self.save(); self.publish_state()
            except ValueError as e:
                res["msg"]=str(e)

        self.pub_ingest.publish(String(json.dumps(res, ensure_ascii=False)))

    def cb_request(self, msg: String):
        """Nhận yêu cầu xuất 'xx-yy-zz' → tìm bin (1..6), nếu có thì pop hàng hóa đúng zz."""
        code = msg.data.strip()
        parts = code.split("-")
        res = {"ok":False,"code":code,"msg":"", "bin_id":None, "row":None, "col":None, "remain":0}
        if len(parts)!=3:
            res["msg"]="Mã không đúng định dạng"; self.pub_export.publish(String(json.dumps(res))); return
        xx, yy, zz = parts[0].strip(), parts[1].strip(), parts[2].strip()
        with self.lock:
            b = self.find_bin_by_xy(xx, yy)
            if not b:
                res["msg"]="Không tìm thấy ô (xx,yy)"; self.pub_export.publish(String(json.dumps(res))); return
            r, c = self.state["row_map"][xx], self.state["col_map"][yy]
            res.update({"row":r,"col":c,"bin_id":bin_id(r,c)})
            # tìm sản phẩm có zz
            idx = next((i for i,s in enumerate(b["items"]) if s.endswith("-"+zz)), -1)
            if idx == -1:
                res["msg"]="Không có ID cần xuất trong ô"; res["remain"]=len(b["items"])
            else:
                b["items"].pop(idx)
                res.update({"ok":True,"msg":"Xuất thành công","remain":len(b["items"])})
                self.save(); self.publish_state()
        self.pub_export.publish(String(json.dumps(res, ensure_ascii=False)))

if __name__ == "__main__":
    rospy.init_node("inventory_manager")
    InventoryManager()
    rospy.spin()
