#include <ros/ros.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <sensor_msgs/image_encodings.h>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <zbar.h>
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>

#include "my_camera/BarcodeData.h"

using namespace zbar;

// Auto Canny
cv::Mat autoCanny(const cv::Mat& gray, double sigma = 0.33)
{
    cv::Scalar mean_val = cv::mean(gray);
    double v = mean_val[0];
    int lower = static_cast<int>(std::max(0.0, (1.0 - sigma) * v));
    int upper = static_cast<int>(std::min(255.0, (1.0 + sigma) * v));
    cv::Mat edges;
    cv::Canny(gray, edges, lower, upper);
    return edges;
}

static cv::Rect clampRect(const cv::Rect& r, const cv::Size& sz)
{
    int x = std::max(r.x, 0);
    int y = std::max(r.y, 0);
    int w = std::min(r.width,  sz.width - x);
    int h = std::min(r.height, sz.height - y);
    if (w <= 0 || h <= 0) return cv::Rect();
    return cv::Rect(x, y, w, h);
}

class VisionNode
{
private:
    ros::NodeHandle nh_;
    image_transport::ImageTransport it_;
    image_transport::Subscriber image_sub_;
    image_transport::Publisher  debug_pub_;
    image_transport::Publisher  canny_pub_;
    ros::Publisher barcode_pub_;
    ImageScanner scanner_;

    // Params
    double min_area_;
    bool   use_auto_canny_;
    int    canny_low_;
    int    canny_high_;
    int    dilate_iter_;

    // lọc gần vuông + trắng
    double square_ratio_eps_;
    double white_min_v_;
    double white_max_s_;

public:
    VisionNode() : it_(nh_)
    {
        ros::NodeHandle pnh("~");

        pnh.param("min_area",         min_area_,         800.0);
        pnh.param("auto_canny",       use_auto_canny_,   true);
        pnh.param("canny_low",        canny_low_,        30);
        pnh.param("canny_high",       canny_high_,       120);
        pnh.param("dilate_iter",      dilate_iter_,      2);

        pnh.param("square_ratio_eps", square_ratio_eps_, 0.25);  // cho phép lệch nhiều hơn vì góc nhìn
        pnh.param("white_min_v",      white_min_v_,      160.0); // V >= 160
        pnh.param("white_max_s",      white_max_s_,      90.0);  // S <= 90

        image_sub_ = it_.subscribe("/camera/image_raw", 1, &VisionNode::imageCallback, this);
        debug_pub_ = it_.advertise("/vision_node/debug_image", 1);
        canny_pub_ = it_.advertise("/vision_node/canny_image", 1);

        barcode_pub_ = nh_.advertise<my_camera::BarcodeData>("/inventory/barcode_data", 10);

        scanner_.set_config(ZBAR_NONE,   ZBAR_CFG_ENABLE, 0);
        scanner_.set_config(ZBAR_CODE39, ZBAR_CFG_ENABLE, 1);

        ROS_INFO("VisionNode ready (min_area=%.1f, square_eps=%.2f, white V>=%.1f, S<=%.1f)",
                 min_area_, square_ratio_eps_, white_min_v_, white_max_s_);
    }

    bool isWhiteCenter(const cv::Mat& bgr, const cv::RotatedRect& rr)
    {
        cv::Rect bbox = clampRect(rr.boundingRect(), bgr.size());
        if (bbox.width <= 0 || bbox.height <= 0) return false;

        // chỉ lấy vùng trung tâm ~ 60% để tránh dính tay/nền
        int cx = bbox.x + bbox.width  / 2;
        int cy = bbox.y + bbox.height / 2;
        int ww = static_cast<int>(bbox.width  * 0.6);
        int hh = static_cast<int>(bbox.height * 0.6);
        cv::Rect inner(cx - ww/2, cy - hh/2, ww, hh);
        inner = clampRect(inner, bgr.size());
        if (inner.width <= 0 || inner.height <= 0) return false;

        cv::Mat roi_bgr = bgr(inner);
        cv::Mat roi_hsv;
        cv::cvtColor(roi_bgr, roi_hsv, cv::COLOR_BGR2HSV);
        cv::Scalar mean_hsv = cv::mean(roi_hsv);
        double S = mean_hsv[1];
        double V = mean_hsv[2];

        return (V >= white_min_v_ && S <= white_max_s_);
    }

    void imageCallback(const sensor_msgs::ImageConstPtr& msg)
    {
        cv_bridge::CvImagePtr cv_ptr;
        try {
            cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
        } catch (cv_bridge::Exception& e) {
            ROS_ERROR("cv_bridge exception: %s", e.what());
            return;
        }

        cv::Mat img_bgr = cv_ptr->image;
        cv::Mat img_gray, img_blur;
        cv::cvtColor(img_bgr, img_gray, cv::COLOR_BGR2GRAY);
        cv::GaussianBlur(img_gray, img_blur, cv::Size(5,5), 0);

        cv::Mat img_canny;
        if (use_auto_canny_)
            img_canny = autoCanny(img_blur, 0.33);
        else
            cv::Canny(img_blur, img_canny, canny_low_, canny_high_);

        if (dilate_iter_ > 0)
            cv::dilate(img_canny, img_canny, cv::Mat(), cv::Point(-1,-1), dilate_iter_);

        // publish canny debug
        canny_pub_.publish(cv_bridge::CvImage(msg->header, "mono8", img_canny).toImageMsg());

        // contours
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(img_canny, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

        cv::Mat debug_img = img_bgr.clone();
        my_camera::BarcodeData data_msg;
        data_msg.is_rectangle = false;
        data_msg.data.clear();

        int best_idx = -1;
        double best_area = 0.0;
        cv::RotatedRect best_rr;

        for (size_t i = 0; i < contours.size(); ++i)
        {
            double area = cv::contourArea(contours[i]);
            if (area < min_area_) continue;

            cv::RotatedRect rr = cv::minAreaRect(contours[i]);
            float w = rr.size.width;
            float h = rr.size.height;
            if (w <= 1.f || h <= 1.f) continue;

            double ratio = std::max(w,h) / std::min(w,h); // >=1
            if (std::fabs(ratio - 1.0) > square_ratio_eps_)
                continue; // không gần vuông

            // kiểm tra độ “đặc” trong bounding box
            double rectArea = static_cast<double>(w) * static_cast<double>(h);
            double fill_ratio = area / rectArea;
            if (fill_ratio < 0.5) // quá rỗng, có thể là rác
                continue;

            // kiểm tra màu trắng
            if (!isWhiteCenter(img_bgr, rr))
                continue;

            if (area > best_area) {
                best_area = area;
                best_idx = static_cast<int>(i);
                best_rr = rr;
            }
        }

        if (best_idx != -1)
        {
            data_msg.is_rectangle = true; // dùng như flag "tìm được box trắng"

            // vẽ hình chữ nhật quay
            cv::Point2f pts[4];
            best_rr.points(pts);
            for (int j = 0; j < 4; ++j) {
                cv::line(debug_img, pts[j], pts[(j+1)%4], cv::Scalar(0,255,0), 3);
            }

            // quét barcode trong bounding box
            cv::Rect roi = clampRect(best_rr.boundingRect(), img_gray.size());
            cv::Mat roi_gray = img_gray(roi);

            zbar::Image zbar_img(roi_gray.cols, roi_gray.rows,
                                 "Y800",
                                 (uchar*)roi_gray.data,
                                 roi_gray.cols * roi_gray.rows);
            scanner_.scan(zbar_img);

            for (zbar::Image::SymbolIterator sym = zbar_img.symbol_begin();
                 sym != zbar_img.symbol_end(); ++sym)
            {
                data_msg.data = sym->get_data();
                cv::putText(debug_img, data_msg.data, roi.tl(),
                            cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0,255,0), 2);
                break;
            }

            if (data_msg.data.empty()) {
                cv::putText(debug_img, "WHITE CUBE DETECTED", roi.tl(),
                            cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0,255,0), 2);
            }
        }

        barcode_pub_.publish(data_msg);
        debug_pub_.publish(cv_bridge::CvImage(msg->header,"bgr8",debug_img).toImageMsg());
    }
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "vision_node");
    VisionNode vn;
    ros::spin();
    return 0;
}
