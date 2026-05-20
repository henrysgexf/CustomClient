#include <memory>
#include <string>
#include <thread>
#include <vector>
#include <opencv2/opencv.hpp>
#include <atomic>
#include <rclcpp/rclcpp.hpp>

#include <rclcpp/logging.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <image_transport/image_transport.hpp>
#include <std_msgs/msg/float64.hpp>
#include <camera_info_manager/camera_info_manager.hpp>

#include "IMVApi.h"  //IRay api
#include "IMVDefines.h"

//debug
static time_t pret = time(NULL);
static int tmpCnt = 0;
static int imgCnt = 0;
static double timeGap;
static uint32_t cnt = 0;
namespace Pname
{
// Parameters' Name
const std::string exposure = "exposure_time";
const std::string gain = "gain";
const std::string acsn = "camera_acsn";
const std::string prefix = "camera_namespace";
const std::string strategy = "use_sensor_data_qos";
const std::string fps = "fps";

const std::string info_url = "camera_info_file";
// about topic
const std::string topic = "/capture";
}
namespace rmCamera
{
class CameraNode : public rclcpp::Node
{
public:
    using setRes = rcl_interfaces::msg::SetParametersResult;
    explicit CameraNode(const rclcpp::NodeOptions& options);
    ~CameraNode();
    //debug
    uint64_t cam_time = 0;
    std::atomic<int64_t> t1_ = 0;
    int64_t t2_ = 0;
    setRes parametersCallback(const std::vector<rclcpp::Parameter>& parameters);
    void sdkList();
    void declareParams();
    void readCamInfo();
    void onTrigger();
    static void onGetFrame(IMV_Frame* frame, void* pUser);
    void grab(IMV_Frame* pFrame, unsigned char* frameBuf, rclcpp::Time &timeStamp);
    void open(std::string& acsn);
    setRes setExpo(const double expo_us);
    setRes setGain(const double gain_db);
    //debug
    setRes setOffset(const double offset);

private:
    int height_;
    int width_;
    double expo_us;
    double gain_db;
    double fps;
    bool debug_;
    double time_offset = 0;
    std::atomic<bool> frame_ok = true;
    std::string camera_type_;
    std::string camera_acsn_;
    std::string camera_namespace_;
    std::string info_url_;

    // Parameters
    sensor_msgs::msg::Image image_msg_;
    sensor_msgs::msg::CameraInfo camera_info_msg_;
    image_transport::CameraPublisher camera_pub_;
    std::unique_ptr<camera_info_manager::CameraInfoManager> camera_info_manager_;
    OnSetParametersCallbackHandle::SharedPtr params_callback_handle_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr hz_;
    rclcpp::TimerBase::SharedPtr SoftwareTrigger;
    rclcpp::Time TimeStamp,TimeStamp0,TimeStamp1;
    int fail_count_ = 0;
    int ret = IMV_OK;  // 返回状态
    IMV_HANDLE devHandle = nullptr;
    IMV_DeviceInfo*	pDevInfo = nullptr;
    IMV_Frame frame;

    IMV_DeviceList deviceInfoList;
    const IMV_EPixelType convertFormat = gvspPixelBGR8;
  
};
}
