#include <time.h>
#include <fstream>
#include <iostream>
#include <math.h>
#include <pthread.h>
#include <thread>
#include <chrono>
#include <numeric>
#include <boost/thread/mutex.hpp>
#include <boost/thread/shared_mutex.hpp>
#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/Geometry>

// ros头文件
#include <ros/ros.h>
#include <yaml-cpp/yaml.h>
#include <ros/package.h>
#include <image_transport/image_transport.h>
#include <cv_bridge/cv_bridge.h>
#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>

// opencv头文件
#include <opencv2/core/core.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/aruco.hpp>
#include <opencv2/aruco/dictionary.hpp>
#include <opencv2/aruco/charuco.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/core/eigen.hpp>

// topic 头文件
#include <geometry_msgs/Point.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Pose.h>
#include <std_msgs/Bool.h>
#include <prometheus_msgs/DetectionInfo.h>

// MavROS for PX4 control
#include <mavros_msgs/State.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>

#include "printf_utils.h"

using namespace std;
using namespace cv;

// 输入图像
image_transport::Subscriber image_subscriber;
// 输入开关量
ros::Subscriber switch_subscriber;
// 发布目标在相机下到位姿
ros::Publisher position_pub;
// 发布识别后的图像
image_transport::Publisher landpad_pub;

// MavROS publishers and subscribers
ros::Publisher local_pos_pub;  // For setpoint_position/local
ros::Subscriber state_sub;     // For mavros/state
ros::Subscriber local_pos_sub; // For mavros/local_position/pose
ros::ServiceClient arming_client;  // For arming
ros::ServiceClient set_mode_client;  // For offboard mode

//-------------VISION-----------
Mat img;
prometheus_msgs::DetectionInfo pose_now;

double calculation_time;

// 相机话题中的图像同步相关变量
int frame_width, frame_height;
cv::Mat cam_image_copy;
boost::shared_mutex mutex_image_callback;
bool image_status = false;
boost::shared_mutex mutex_image_status;

// 接收消息，允许暂停检测
bool is_suspanded = false;

// MavROS state
mavros_msgs::State current_state;
geometry_msgs::PoseStamped current_pose;

// 图像接收回调函数，接收web_cam的话题，并将图像保存在cam_image_copy中
void cameraCallback(const sensor_msgs::ImageConstPtr &msg)
{
    cv_bridge::CvImagePtr cam_image;

    try
    {
        cam_image = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
    }
    catch (cv_bridge::Exception &e)
    {
        PCOUT(0, RED, std::string("cv_bridge exception:") + e.what());
        return;
    }

    if (cam_image)
    {
        {
            boost::unique_lock<boost::shared_mutex> lockImageCallback(mutex_image_callback);
            cam_image_copy = cam_image->image.clone();
        }
        {
            boost::unique_lock<boost::shared_mutex> lockImageStatus(mutex_image_status);
            image_status = true;
        }
        frame_width = cam_image->image.size().width;
        frame_height = cam_image->image.size().height;
    }
    return;
}

// 用此函数查看是否收到图像话题
bool getImageStatus(void)
{
    boost::shared_lock<boost::shared_mutex> lock(mutex_image_status);
    return image_status;
}

void switchCallback(const std_msgs::Bool::ConstPtr &msg)
{
    is_suspanded = !(bool)msg->data;
}

void state_cb(const mavros_msgs::State::ConstPtr& msg) {
    current_state = *msg;
}

void local_pos_cb(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    current_pose = *msg;
}

// 根据id，方法该二维码的边长，landpad的原点
inline float idToPosition(int id, double id_to8_t[3], float landpad_det_len)
{

    float scale = 0;
    constexpr float big = 0.666667;
    constexpr float small = 0.133334;
    switch (id)
    {
    case 19:
    case 43:
        scale = big;
        id_to8_t[0] = 0.;
        id_to8_t[1] = 0.;
        id_to8_t[2] = 0.;
        break;
    case 1:
        id_to8_t[0] = -(landpad_det_len * big + landpad_det_len * small) / 2.;
        id_to8_t[1] = (landpad_det_len * big + landpad_det_len * small) / 2.;
        id_to8_t[2] = 0.;
        scale = small;
        break;
    case 2:
        id_to8_t[0] = -(landpad_det_len * big + landpad_det_len * small) / 2.;
        id_to8_t[1] = -(landpad_det_len * big + landpad_det_len * small) / 2.;
        id_to8_t[2] = 0.;
        scale = small;
        break;
    case 3:
        id_to8_t[0] = (landpad_det_len * big + landpad_det_len * small) / 2.;
        id_to8_t[1] = -(landpad_det_len * big + landpad_det_len * small) / 2.;
        id_to8_t[2] = 0.;
        scale = small;
        break;
    case 4:
        id_to8_t[0] = (landpad_det_len * big + landpad_det_len * small) / 2.;
        id_to8_t[1] = (landpad_det_len * big + landpad_det_len * small) / 2.;
        id_to8_t[2] = 0.;
        scale = small;
        break;
    }
    return scale;
}

// Function to set offboard mode and arm the drone
bool setOffboardAndArm() {
    mavros_msgs::SetMode offb_set_mode;
    offb_set_mode.request.custom_mode = "OFFBOARD";

    mavros_msgs::CommandBool arm_cmd;
    arm_cmd.request.value = true;

    ros::Time last_request = ros::Time::now();

    while (ros::ok()) {
        if (current_state.mode != "OFFBOARD" &&
            (ros::Time::now() - last_request > ros::Duration(5.0))) {
            if (set_mode_client.call(offb_set_mode) &&
                offb_set_mode.response.mode_sent) {
                PCOUT(0, GREEN, "Offboard enabled");
            }
            last_request = ros::Time::now();
        } else {
            if (!current_state.armed &&
                (ros::Time::now() - last_request > ros::Duration(5.0))) {
                if (arming_client.call(arm_cmd) &&
                    arm_cmd.response.success) {
                    PCOUT(0, GREEN, "Vehicle armed");
                    return true;
                }
                last_request = ros::Time::now();
            }
        }
        ros::spinOnce();
        ros::Duration(0.5).sleep();
    }
    return false;
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "landpad_det_px4");
    ros::NodeHandle nh("~");
    image_transport::ImageTransport it(nh);

    std::string camera_topic, camera_info;
    int uav_id = 1;  // Default UAV ID
    if (nh.getParam("camera_topic", camera_topic))
    {
        PCOUT(0, GREEN, std::string("camera_topic is ") + camera_topic);
    }
    else
    {
        camera_topic = "/prometheus/camera/rgb/image_raw";
        PCOUT(0, YELLOW, std::string("didn't find parameter camera_topic, and camera_topic set to") + camera_topic);
    }

    if (nh.getParam("camera_info", camera_info))
    {
        PCOUT(0, GREEN, std::string("camera_info is ") + camera_info);
    }
    else
    {
        camera_info = "camera_param.yaml";
        PCOUT(0, YELLOW, std::string("didn't find parameter camera_info, and camera_info set to") + camera_info);
    }

    if (nh.getParam("uav_id", uav_id))
    
    {
        PCOUT(0, GREEN, std::string("uav_id ") + std::to_string(uav_id));
    }
    else
    {
        PCOUT(0, YELLOW, std::string("didn't find parameter uav_id, set to 1"));
    }

    position_pub = nh.advertise<prometheus_msgs::DetectionInfo>("/uav" + std::to_string(uav_id) + "/prometheus/object_detection/landpad_det", 10);

    // 接收开关话题
    switch_subscriber = nh.subscribe("/uav" + std::to_string(uav_id) + "/prometheus/switch/landpad_det", 10, switchCallback);

    // 接收图像的话题
    image_subscriber = it.subscribe(camera_topic.c_str(), 1, cameraCallback);
    // 发布ArUco检测结果的话题
    landpad_pub = it.advertise("/uav" + std::to_string(uav_id) + "/prometheus/camera/rgb/image_landpad_det", 1);

    // MavROS setups (assuming mavros is running with /mavros namespace)
    local_pos_pub = nh.advertise<geometry_msgs::PoseStamped>("/mavros/setpoint_position/local", 10);
    state_sub = nh.subscribe<mavros_msgs::State>("/mavros/state", 10, state_cb);
    local_pos_sub = nh.subscribe<geometry_msgs::PoseStamped>("/mavros/local_position/pose", 10, local_pos_cb);
    arming_client = nh.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");
    set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");

    sensor_msgs::ImagePtr msg_ellipse;

    std::string ros_path = ros::package::getPath("prometheus_detection");

    // 读取参数文档camera_param.yaml中的参数值；
    YAML::Node camera_config = YAML::LoadFile(camera_info);
    // 相机内部参数
    double fx = camera_config["fx"].as<double>();
    double fy = camera_config["fy"].as<double>();
    double cx = camera_config["x0"].as<double>();
    double cy = camera_config["y0"].as<double>();
    // 相机畸变系数
    double k1 = camera_config["k1"].as<double>();
    double k2 = camera_config["k2"].as<double>();
    double p1 = camera_config["p1"].as<double>();
    double p2 = camera_config["p2"].as<double>();
    double k3 = camera_config["k3"].as<double>();

    double landpad_det_len = camera_config["landpad_det_len"].as<double>();

    //--------------------------相机参数赋值---------------------
    // 相机内参
    Mat camera_matrix = (Mat_<double>(3,3) << fx, 0, cx, 0, fy, cy, 0, 0, 1);
    // 相机畸变参数
    Mat distortion_coefficients = (Mat_<double>(5,1) << k1, k2, p1, p2, k3);

    // ArUco Marker字典选择
    Ptr<cv::aruco::Dictionary> dictionary = cv::aruco::getPredefinedDictionary(cv::aruco::DICT_6X6_250);

    float last_x(0), last_y(0), last_z(0), last_yaw(0), last_az(0), last_ay(0), last_ax(0), last_qx(0), last_qy(0), last_qz(0), last_qw(0);
    // 切换标志位，是否检测
    bool switch_state = is_suspanded;

    // Set offboard and arm once at start
    if (!setOffboardAndArm()) {
        PCOUT(0, RED, "Failed to set offboard and arm");
        return -1;
    }

    // 节点运行频率： 20hz
    ros::Rate loopRate(20);
    while (ros::ok())
    {
        ros::spinOnce();
        if (!getImageStatus() && ros::ok())
        {
            PCOUT(-1, WHITE, "Waiting for image");
            continue;
        }
        PCOUT(-1, GREEN, "RUNING ...");

        if (switch_state != is_suspanded)
        {
            switch_state = is_suspanded;
            if (!is_suspanded)
            {
                PCOUT(0, WHITE, "Start Detection");
            }
            else
            {
                PCOUT(0, WHITE, "Stop Detection");
            }
        }

        if (!is_suspanded)
        {
            {
                boost::unique_lock<boost::shared_mutex> lockImageCallback(mutex_image_callback);
                img = cam_image_copy.clone();
            }

            clock_t start = clock();

            // ArUco detection logic (same as original)
            std::vector<int> markerids, markerids_deted;
            vector<vector<Point2f>> markerCorners, markerCorners_deted, rejectedCandidate;

            Ptr<cv::aruco::DetectorParameters> parameters = cv::aruco::DetectorParameters::create();
            cv::aruco::detectMarkers(img, dictionary, markerCorners_deted, markerids_deted, parameters, rejectedCandidate);

            int landpad_id[6]{19, 43, 1, 2, 3, 4};
            for (auto i = std::begin(landpad_id); i != std::end(landpad_id); ++i)
            {
                for (int ii = 0; ii < markerids_deted.size(); ++ii)
                {
                    if (markerids_deted[ii] == *i)
                    {
                        markerCorners.push_back(markerCorners_deted[ii]);
                        markerids.push_back(*i);
                        break;
                    }
                }
                if (!markerids.empty())
                    break;
            }

            if (!markerids.empty())
            {
                aruco::drawDetectedMarkers(img, markerCorners, markerids);
                double id_to8_t[3];
                float scale = idToPosition(markerids[0], id_to8_t, landpad_det_len);

                vector<Vec3d> rvecs, tvecs;
                aruco::estimatePoseSingleMarkers(markerCorners, landpad_det_len * scale, camera_matrix, distortion_coefficients, rvecs, tvecs);
                aruco::drawAxis(img, camera_matrix, distortion_coefficients, rvecs[0], tvecs[0], landpad_det_len * scale * 0.5f);

                cv::Mat rotation_matrix;
                cv::Rodrigues(rvecs[0], rotation_matrix);
                Eigen::Matrix3d rotation_matrix_eigen;
                cv::cv2eigen(rotation_matrix, rotation_matrix_eigen);
                Eigen::Quaterniond q = Eigen::Quaterniond(rotation_matrix_eigen);
                q.normalize();

                std::vector<double> vec_t{tvecs[0][0], tvecs[0][1], tvecs[0][2]};
                cv::Mat vec_t_mat = cv::Mat(vec_t);
                vec_t_mat.convertTo(vec_t_mat, CV_32FC1);

                cv::Mat id_to8_t_mat = cv::Mat(3, 1, CV_32FC1, id_to8_t);
                rotation_matrix.convertTo(rotation_matrix, CV_32FC1);
                cv::Mat id_8_t = rotation_matrix * id_to8_t_mat + vec_t_mat;

                float o_tx = id_8_t.at<float>(0);
                float o_ty = id_8_t.at<float>(1);
                float o_tz = id_8_t.at<float>(2);

                float r11 = rotation_matrix.ptr<float>(0)[0];
                float r12 = rotation_matrix.ptr<float>(0)[1];
                float r13 = rotation_matrix.ptr<float>(0)[2];
                float r21 = rotation_matrix.ptr<float>(1)[0];
                float r22 = rotation_matrix.ptr<float>(1)[1];
                float r23 = rotation_matrix.ptr<float>(1)[2];
                float r31 = rotation_matrix.ptr<float>(2)[0];
                float r32 = rotation_matrix.ptr<float>(2)[1];
                float r33 = rotation_matrix.ptr<float>(2)[2];

                float thetaz = atan2(r21, r11) / CV_PI * 180;
                float thetay = atan2(-1 * r31, sqrt(r32 * r32 + r33 * r33)) / CV_PI * 180;
                float thetax = atan2(r32, r33) / CV_PI * 180;

                Eigen::Vector3d eulerVec;
                eulerVec(0) = (thetaz) / 180 * CV_PI;
                double A1_yaw = eulerVec(0);

                pose_now.header.stamp = ros::Time::now();
                pose_now.detected = true;
                pose_now.frame = 0;
                pose_now.position[0] = o_tx;
                pose_now.position[1] = o_ty;
                pose_now.position[2] = o_tz;
                pose_now.attitude[0] = thetaz;
                pose_now.attitude[1] = thetay;
                pose_now.attitude[2] = thetax;
                pose_now.attitude_q[0] = q.x();
                pose_now.attitude_q[1] = q.y();
                pose_now.attitude_q[2] = q.z();
                pose_now.attitude_q[3] = q.w();
                pose_now.sight_angle[0] = atan(o_tx / o_tz);
                pose_now.sight_angle[1] = atan(o_ty / o_tz);
                pose_now.yaw_error = A1_yaw;

                last_x = pose_now.position[0];
                last_y = pose_now.position[1];
                last_z = pose_now.position[2];
                last_az = pose_now.attitude[0];
                last_ay = pose_now.attitude[1];
                last_ax = pose_now.attitude[2];
                last_qx = pose_now.attitude_q[0];
                last_qy = pose_now.attitude_q[1];
                last_qz = pose_now.attitude_q[2];
                last_qw = pose_now.attitude_q[3];
                last_yaw = pose_now.yaw_error;

                // PX4 Control: Compute target pose based on detection
                // Assume landpad is on ground, drone descends to 1m above it, align yaw
                // Convert camera relative to world (assuming camera frame aligned with drone)
                // Here, we add offset: hover at (landpad_x, landpad_y, 1.0), yaw = landpad_yaw
                geometry_msgs::PoseStamped setpoint;
                setpoint.header.stamp = ros::Time::now();
                setpoint.pose.position.x = current_pose.pose.position.x + o_tx;  // Relative to current
                setpoint.pose.position.y = current_pose.pose.position.y + o_ty;
                setpoint.pose.position.z = 1.0;  // Hover at 1m height
                setpoint.pose.orientation.x = q.x();
                setpoint.pose.orientation.y = q.y();
                setpoint.pose.orientation.z = q.z();
                setpoint.pose.orientation.w = q.w();

                local_pos_pub.publish(setpoint);
            }
            else
            {
                pose_now.header.stamp = ros::Time::now();
                pose_now.detected = false;
                pose_now.frame = 0;
                pose_now.position[0] = last_x;
                pose_now.position[1] = last_y;
                pose_now.position[2] = last_z;
                pose_now.attitude[0] = last_az;
                pose_now.attitude[1] = last_ay;
                pose_now.attitude[2] = last_ax;
                pose_now.attitude_q[0] = last_qx;
                pose_now.attitude_q[1] = last_qy;
                pose_now.attitude_q[2] = last_qz;
                pose_now.attitude_q[3] = last_qw;
                pose_now.sight_angle[0] = atan(last_x / last_z);
                pose_now.sight_angle[1] = atan(last_y / last_z);
                pose_now.yaw_error = last_yaw;

                // PX4 Control: If not detected, hover at current position
                geometry_msgs::PoseStamped setpoint;
                setpoint.header.stamp = ros::Time::now();
                setpoint.pose = current_pose.pose;
                local_pos_pub.publish(setpoint);
            }
            position_pub.publish(pose_now);

            clock_t finish = clock();
            calculation_time = (finish - start) / 1000;

            msg_ellipse = cv_bridge::CvImage(std_msgs::Header(), "bgr8", img).toImageMsg();
            landpad_pub.publish(msg_ellipse);
        }

        loopRate.sleep();
    }
    return 0;
}