#include <atomic>
#include <memory>
#include <string>
#include <thread>
#include <vector>
#include <fstream>
#include <cstring>
#include <sys/statfs.h>
#include <unistd.h>
#include <filesystem>

// OpenCV
#include <opencv2/opencv.hpp>
// ROS
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <camera_info_manager/camera_info_manager.hpp>
#include <image_transport/image_transport.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>

//HK api
#include "MvCameraControl.h"
namespace Pname
{
// Parameters' Name
const std::string exposure = "exposure_time";
const std::string gain     = "gain";
const std::string acsn     = "camera_acsn";
const std::string prefix   = "camera_namespace";
const std::string strategy = "use_sensor_data_qos";
const std::string fps      = "fps";

const bool output = true;

const bool outputTime = false;

// about topic
const std::string topic = "/capture";
}  // namespace Pname

namespace rmCamera
{
class CameraNode : public rclcpp::Node
{
public:
  using SetRes         = rcl_interfaces::msg::SetParametersResult;
  using CamInfoManager = camera_info_manager::CameraInfoManager;
  using TimeP          = rclcpp::Time;
  explicit CameraNode(const rclcpp::NodeOptions & options);
  ~CameraNode();
  //=========================record===========================
  std::mutex mtx;
  std::thread record_thread_;
  std::condition_variable cv_for_record;
  std::string getCurrentDate();
  static constexpr bool record_flag_ = true;
  static constexpr int RECORD_FPS_ = 30;
  const double RATE=1e9/RECORD_FPS_;
  cv::Mat transBuf;
  bool unique_flag_=true;
  std::string get_cur_executable_path_();
  std::string RECORD_DIR_PATH="record/";
  bool storageCheck();

  //================================================================
private:

  std::ofstream debug_out_time_file_;
  double debug_start_time_;

  //======================= common ============================

  int height_;
  int width_;
  double fps_;
  int fail_count_        = 0;
  bool inited_           = false;
  std::atomic<bool> end_ = false;
  std::string info_url_;
  std::string pkg_path_;
  std::string camera_acsn_;
  std::string camera_namespace_;
  std::shared_ptr<sensor_msgs::msg::Image> img_ptr_;
  sensor_msgs::msg::CameraInfo camera_info_msg_;
  image_transport::CameraPublisher camera_pub_;
  std::shared_ptr<CamInfoManager> camera_info_manager_;
  OnSetParametersCallbackHandle::SharedPtr params_callback_handle_;
  std::thread catpure_thread_;
  rmw_qos_profile_t qos;
  SetRes parametersCallback(const std::vector<rclcpp::Parameter> & parameters);
  void declareParams();

  //===========================================================

  //======================= camera ============================
  // time_dif_ = rclcpp::Time - deviceTimeStamp
  rclcpp::Duration time_dif_ = rclcpp::Duration(0, 0);
  // double time_dif_start_;
  double time_dif_b_;
  const double time_dif_k_ = -1.0016999912894604e-05;

  uint64 nRet                = MV_OK;    // 返回状态
  void * hCamera             = nullptr;  // 设备句柄
  double expo_us;
  double gain_db;
  MVCC_INTVALUE temp_int_;
  MVCC_INTVALUE_EX temp_long_;
  MV_FRAME_OUT_INFO_EX frame_info_;  // 帧信息
  MV_FRAME_OUT out_frame_;
  MV_CC_PIXEL_CONVERT_PARAM convertParam;
  void captureFunc();
  void recordFunc();
  int64 computeDif(const int cnt = 3);
  SetRes setExpo(const double expo_us);
  SetRes setGain(const double gain_db);

#define checkFail(nRet, funcName)                                                \
  if (nRet != MV_OK)                                                             \
  {                                                                              \
    RCLCPP_ERROR(this->get_logger(), "HK Error at %s: %#012lX", funcName, nRet); \
    if (inited_)                                                                 \
    {                                                                            \
      throw std::runtime_error("HK Runtime Error.");                             \
    } else                                                                       \
    {                                                                            \
      exit(-1);                                                                  \
    }                                                                            \
  }

  //===========================================================
};
int64 CameraNode::computeDif(const int cnt)
{
  uint64_t tmpHigh = 0;
  uint64_t tmpLow  = 0;
  for (int i = 0; i < cnt; i++)
  {
    TimeP nowt = this->now();
    MV_CC_SetCommandValue(hCamera, "DeviceTimestampLatch");
    // this would return in unit(10 ns).
    // shit hik
    MV_CC_GetIntValueEx(hCamera, "DeviceTimestamp", &temp_long_);
    uint64_t dif = nowt.nanoseconds() - temp_long_.nCurValue * 10;
    tmpHigh += dif >> 32L;
    tmpLow += dif & 0xFFFFFFFFL;
  }
  tmpHigh /= cnt;
  tmpLow /= cnt;
  return (tmpHigh << 32L) + (tmpLow);
}

CameraNode::CameraNode(const rclcpp::NodeOptions & options) : Node("camera_node", options)
{
  if(Pname::outputTime)
  {
    debug_out_time_file_.open(
      "/workspace/Sentry_AutoSystem/src/ros_camera/debug.txt", std::ios::out);
    debug_start_time_ = this->now().seconds();
    debug_out_time_file_<<"nowt, uptime"<<std::endl;
  }
  RCLCPP_INFO(this->get_logger(), "Openning HK Camera.");
  pkg_path_ = ament_index_cpp::get_package_share_directory("ros_camera");
  img_ptr_=std::make_shared<sensor_msgs::msg::Image>();
  //======================record=================
  if constexpr (record_flag_)
  {
    try
    {
      if(!std::filesystem::exists(RECORD_DIR_PATH))
      {
        std::filesystem::create_directories(RECORD_DIR_PATH);
        RCLCPP_INFO(this->get_logger(),"record dir create over!");
      }
    }
    catch(const std::exception& e)
    {
      RCLCPP_ERROR(this->get_logger(), "  record dir create fail: %s", e.what());
    }

    transBuf=cv::Mat(cv::Size(1440,1080),CV_8UC3);

  }
  //====================== list cameras =======================
  {
    MV_CC_DEVICE_INFO_LIST deviceList;
    memset(&deviceList, 0, sizeof(MV_CC_DEVICE_INFO_LIST));
    nRet = MV_CC_EnumDevices(/*MV_GIGE_DEVICE |*/ MV_USB_DEVICE, &deviceList);
    checkFail(nRet, "MV_CC_EnumDevices");
    int camCnt         = deviceList.nDeviceNum;
    std::string totRes = "";
    for (int i = 0; i < camCnt; i++)
    {
      const auto & spInfo = deviceList.pDeviceInfo[i]->SpecialInfo.stUsb3VInfo;
      totRes              = totRes + "(" + ((const char *)spInfo.chSerialNumber) + ")";
      totRes              = totRes + ", ";
    }
    RCLCPP_INFO(this->get_logger(), "HK Find %d Camera: %s", camCnt, totRes.c_str());
  }
  //===========================================================

  //====================== open camera ========================
  {
    MV_CC_DEVICE_INFO_LIST deviceList;
    memset(&deviceList, 0, sizeof(MV_CC_DEVICE_INFO_LIST));
    nRet = MV_CC_EnumDevices(/*MV_GIGE_DEVICE |*/ MV_USB_DEVICE, &deviceList);
    checkFail(nRet, "MV_CC_EnumDevices");

    int camCnt = deviceList.nDeviceNum;
    if (camCnt == 0)  // 没有连接设备
    {
      RCLCPP_ERROR(this->get_logger(), "HK no device found!");
      return;
    }

    int nowCamIdx = 0;
    const MV_USB3_DEVICE_INFO & spInfo =
      deviceList.pDeviceInfo[nowCamIdx]->SpecialInfo.stUsb3VInfo;
    camera_acsn_ = (const char *)spInfo.chSerialNumber;
    declareParams();  // noexcept
    //=================== read Camera Info ======================
    {
      if (camera_info_manager_.get() == nullptr)
      {
        camera_info_manager_ = std::make_shared<CamInfoManager>(this, camera_acsn_);
      }
      if (camera_info_manager_->validateURL(info_url_))
      {
        camera_info_manager_->loadCameraInfo(info_url_);
        camera_info_msg_ = camera_info_manager_->getCameraInfo();
      } else
      {
        RCLCPP_ERROR(this->get_logger(), "Invalid camera info URL: %s", info_url_.c_str());
        return;
      }
    }
    //===========================================================

    //====================== open camera ========================
    // 相机初始化。初始化成功后，才能调用任何其他相机相关的操作接口
    nRet = MV_CC_CreateHandle(&hCamera, deviceList.pDeviceInfo[nowCamIdx]);
    checkFail(nRet, "MV_CC_CreateHandle");
    nRet = MV_CC_OpenDevice(hCamera);  // connect with the camera
    checkFail(nRet, "MV_CC_OpenDevice");

    // 获得相机的特性描述结构体。该结构体中包含了相机可设置的各种参数的范围信息。
    // 决定了相关函数的参数
    MV_CC_GetIntValue(hCamera, "Width", &temp_int_);
    width_ = temp_int_.nCurValue;
    MV_CC_GetIntValue(hCamera, "Height", &temp_int_);
    height_ = temp_int_.nCurValue;

    // 0x01080009 for BayerRG8
    MV_CC_SetEnumValue(hCamera, "PixelFormat", 0x01080009);
    // 0 for Bits_8, 3 for Bits_12
    MV_CC_SetEnumValue(hCamera, "ADCBitDepth", 0);

    // 设置为连续取图
    MV_CC_SetEnumValue(hCamera, "AcquisitionMode", 2);
    // 打开帧率控制
    MV_CC_SetBoolValue(hCamera, "AcquisitionFrameRateEnable", true);
    // 控制帧率
    MV_CC_SetFloatValue(hCamera, "AcquisitionFrameRate", float(fps_));

    // MV_CC_SetBoolValue(hCamera, "AcquisitionFrameRateEnable", false);

    // 设置触发模式为off
    MV_CC_SetEnumValue(hCamera, "TriggerMode", MV_TRIGGER_MODE_OFF);
    // // 设置触发模式为on, 软触发
    // MV_CC_SetEnumValue(hCamera, "TriggerMode", MV_TRIGGER_MODE_ON);
    // MV_CC_SetEnumValue(hCamera, "TriggerSource", MV_TRIGGER_SOURCE_SOFTWARE);

    MV_CC_SetEnumValue(hCamera, "ExposureAuto", MV_EXPOSURE_AUTO_MODE_OFF);
    MV_CC_SetEnumValue(hCamera, "ExposureMode", MV_EXPOSURE_MODE_TIMED);
    setExpo(expo_us);

    MV_CC_SetEnumValue(hCamera, "GainAuto", MV_GAIN_MODE_OFF);
    setGain(gain_db);

    // 需要设置设备图像缓存大小, 因为软触发的异步取图会有图像堆积
    MV_CC_SetImageNodeNum(hCamera, 1);
    // "Gamma";

    MV_CC_SetBayerFilterEnable(hCamera, true);
    // Bayer的插值方法 0-快速 1-均衡 2-最优（默认为最优）
    MV_CC_SetBayerCvtQuality(hCamera, 0);

    // auto dif  = computeDif(10);
    // time_dif_ = rclcpp::Duration::from_nanoseconds(dif);
    const double nowtmp = this->now().seconds();
    const double dif = computeDif(10)*1e-9; // time_dif_ = t*k+b
    if(Pname::outputTime)
    {
      const double tmpnow = this->now().seconds();
      debug_out_time_file_<<std::setprecision(12)
        <<tmpnow-debug_start_time_<<", "<<dif-debug_start_time_<<std::endl;
    }
    time_dif_b_ = dif - nowtmp*time_dif_k_;
    RCLCPP_INFO(this->get_logger(), "cam_time_dif_ k(%.6f) b(%.6f)", 
      time_dif_k_, time_dif_b_);

    // 开始取流
    MV_CC_StartGrabbing(hCamera);
    MV_CC_SetGrabStrategy(hCamera, MV_GrabStrategy_LatestImagesOnly);
  }
  //===========================================================
  inited_ = true;

  camera_pub_ =
    image_transport::create_camera_publisher(this, camera_namespace_ + Pname::topic, qos);

  img_ptr_->data.resize(height_ * width_ * 3);
  img_ptr_->header.frame_id      = "camera";
  img_ptr_->header.stamp.nanosec = 0;
  img_ptr_->encoding             = "bgr8";

  params_callback_handle_ = this->add_on_set_parameters_callback(
    std::bind(&CameraNode::parametersCallback, this, std::placeholders::_1));

  catpure_thread_ = std::thread(&CameraNode::captureFunc, this);
  if constexpr (record_flag_)record_thread_ =std::thread(&CameraNode::recordFunc,this);
}
void CameraNode::captureFunc()
{
  static time_t pret = time(NULL);
  static time_t pret_for_record = time(NULL);

  static int tmpCnt  = 0;
  static int imgCnt  = 0;

  while (rclcpp::ok())
  {
    /*
    经测试, GetImageBuffer 并不会占用数据的传输时间(8位深*1440*1080=1.5M, 传输约3ms)
    传入等待时间只是单纯的查看是否有可用缓存, 如果有可用缓存会立即返回
    GetImageBuffer在有图的时候只会占用非常少的时间用来查询
    */
    // auto t0 = std::chrono::high_resolution_clock::now();
    nRet    = MV_CC_GetImageBuffer(hCamera, &out_frame_, 50);
    const auto nowBufTime = this->now();
    const auto calcCapTime = nowBufTime - std::chrono::microseconds(int64(3*1e3+expo_us*0.5));
    // auto t1 = std::chrono::high_resolution_clock::now();
    if (nRet == MV_OK)
    {
      fail_count_ = 0;
      frame_info_ = out_frame_.stFrameInfo;

      if constexpr (record_flag_)
      {
        // auto t6 = std::chrono::high_resolution_clock::now();
        if(!img_ptr_.unique())
        {
          std::lock_guard<std::mutex> g(mtx);
          //0.2-0.3ms
          img_ptr_.reset(new sensor_msgs::msg::Image());
          img_ptr_->data.resize(height_ * width_ * 3);
          img_ptr_->header.frame_id      = "camera";
          img_ptr_->header.stamp.nanosec = 0;
          img_ptr_->encoding             = "bgr8";
        }
        // auto t7 = std::chrono::high_resolution_clock::now();
        // RCLCPP_INFO(this->get_logger(),"%f",(t7-t6).count()*1e-6);
      }
      
      //海康的时间戳单位是10ns, 史!
      int64 capTime_ =
        (int64(frame_info_.nDevTimeStampHigh) << 32l) | int64(frame_info_.nDevTimeStampLow);
      const double tmpNowT = this->now().seconds();
      const double tmp = time_dif_k_*tmpNowT + time_dif_b_;
      TimeP capTime = rclcpp::Time(capTime_ * 10 + tmp, RCL_ROS_TIME);

      convertParam.nWidth         = width_;
      convertParam.nHeight        = height_;
      convertParam.pSrcData       = out_frame_.pBufAddr;
      convertParam.nSrcDataLen    = frame_info_.nFrameLen;
      convertParam.enSrcPixelType = frame_info_.enPixelType;
      convertParam.enDstPixelType = PixelType_Gvsp_BGR8_Packed;
      convertParam.pDstBuffer     = img_ptr_->data.data();
      convertParam.nDstBufferSize = frame_info_.nWidth * frame_info_.nHeight * 3;
      /*
      在保证图像已经传输完成的情况下, 占用时间的大头变为
      ConvertPixelType 和 FreeImageBuffer, 这两个一般一起用
      占用时间从4ms到7ms不等
      */
      // auto t2 = std::chrono::high_resolution_clock::now();
      MV_CC_ConvertPixelType(hCamera, &convertParam);
      MV_CC_FreeImageBuffer(hCamera, &out_frame_);
      // auto t3 = std::chrono::high_resolution_clock::now();

      // img_.header.stamp = capTime - rclcpp::Duration(0, (expo_us * 1000) * 0.5);
      img_ptr_->header.stamp = calcCapTime;
      // img_.header.stamp = capTime;
      // RCLCPP_INFO(this->get_logger(), "captime_ %.3f", capTime_*10/1.0e9);
      // RCLCPP_INFO(this->get_logger(), "this cap %.3f", capTime.nanoseconds()/1.0e9);

      camera_info_msg_.height = img_ptr_->height = height_;
      camera_info_msg_.width  = img_ptr_->width = width_;
      img_ptr_->step                           = img_ptr_->width * 3;
      /*
      发布耗时一般来看非常少, <0.5ms
      */
      // auto t4 = std::chrono::high_resolution_clock::now();
      camera_pub_.publish((*img_ptr_), camera_info_msg_);
      // auto t5 = std::chrono::high_resolution_clock::now();

      // const double now_time =
      //   img_.header.stamp.sec * 1.0e3 + img_.header.stamp.nanosec * 1.0e-6; /**< ms*/
      // RCLCPP_INFO(this->get_logger(), "camera time stamp: %lf ms", now_time);
      // if(imgCnt % 20 == 0)
      //   RCLCPP_INFO(this->get_logger(), "%.3f %.3f %.3f",
      //   (t1-t0).count()*1e-6, (t3-t2).count()*1e-6, (t5-t4).count()*1e-6);
      // RCLCPP_INFO(this->get_logger(),"%f",(t0-t4).count()*1e-6);

      imgCnt++;
      tmpCnt++;
      time_t nowt = time(NULL);
      if (nowt - pret >= 2)
      {
        if (Pname::output)
        {
          RCLCPP_INFO(this->get_logger(),
                      "Collected %d, Current FPS %.1f",
                      imgCnt,
                      tmpCnt / double(nowt - pret));
          pret   = nowt;
          tmpCnt = 0;
        }
        if(Pname::outputTime)
        {
          const double dif = computeDif(2)*1e-9; // time_dif_ = t*k+b
          const double tmpnow = this->now().seconds();
          debug_out_time_file_<<std::setprecision(12)
            <<tmpnow-debug_start_time_<<", "<<dif-debug_start_time_<<std::endl;
        }
      }
    } else
    {
      fail_count_++;
      MV_CC_StopGrabbing(hCamera);
      if (fail_count_ % 5 == 0)
      {
        RCLCPP_WARN(this->get_logger(), "Fail Get Buffer %#012lX.", nRet);
      }
      if (fail_count_ >= 15)
      {
        checkFail(nRet, "MV_CC_GetImageBuffer");
      }
      MV_CC_StartGrabbing(hCamera);
    }
  }
}
void CameraNode::recordFunc()
{
  std::this_thread::sleep_for(std::chrono::milliseconds(5000));
  time_t pre_time = time(NULL);
  while(rclcpp::ok())
  {
    std::string file_path=RECORD_DIR_PATH+getCurrentDate()+".mp4";
    cv::VideoWriter recorder;
    recorder.open(file_path,
                  cv::CAP_ANY,
                  cv::VideoWriter::fourcc('m','p','4','v'),
                  RECORD_FPS_,
                  cv::Size(1440,1080),
                  true);
    if (!recorder.isOpened())
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to open video file for recording.");
      return;
    }

    if(!storageCheck())return;

    auto pret = std::chrono::high_resolution_clock::now();
    while (rclcpp::ok())
    {
      time_t now_time = time(NULL);
      if(now_time-pre_time>120)
      {
        pre_time=now_time;
        recorder.release();
        break;
      }
      auto nowt = std::chrono::high_resolution_clock::now();
      if((nowt-pret).count()>=RATE)
      {
        pret=nowt;
        std::shared_ptr<sensor_msgs::msg::Image> record_ptr_;
        {
          std::lock_guard<std::mutex> g(mtx);
          record_ptr_=img_ptr_;
        }
        transBuf.data=record_ptr_->data.data();
        // auto t0 = std::chrono::high_resolution_clock::now();

        recorder<<transBuf;
        // auto t1 = std::chrono::high_resolution_clock::now();
        // RCLCPP_INFO(this->get_logger(),"%f",(t1-t0).count()*1e-6);
      }
    }
  }
}
bool CameraNode::storageCheck()
{
  std::string exec_str = get_cur_executable_path_();
  struct statfs diskInfo;
	statfs(exec_str.c_str(), &diskInfo);
  unsigned long long blocksize      = diskInfo.f_bsize;	//每个block里包含的字节数
  unsigned long long freeDisk       = diskInfo.f_bfree * blocksize;	//剩余空间的大小
	unsigned long long availableDisk  = diskInfo.f_bavail * blocksize; 	//可用空间大小
  RCLCPP_INFO(this->get_logger(),"AvailableDisk:%lluGB",availableDisk>>30);
  if((availableDisk>>30)<40)
  {
    RCLCPP_WARN(this->get_logger(),"Memory less than 40GB!Record Shutdown!");
    return false;
  }
  else 
  {
    return true;
  }
}
std::string CameraNode::getCurrentDate()
{
    // 获取当前时间点
    auto now = std::chrono::system_clock::now();

    // 转换为 time_t 类型，以便使用 std::localtime 进行格式化
    std::time_t now_time_t = std::chrono::system_clock::to_time_t(now);

    // 使用 std::localtime 将 time_t 转换为 tm 结构体
    std::tm now_tm = *std::localtime(&now_time_t);

    // 使用 stringstream 格式化日期
    std::ostringstream oss;
    oss << std::put_time(&now_tm, "%Y-%m-%d_%H-%M-%S"); // 格式为 YYYY-MM-DD_HH-MM

    return oss.str();
}
std::string CameraNode::get_cur_executable_path_()
{
    char *p                 = NULL;
    const int len           = 256;
    /// to keep the absolute path of executable's path
    char arr_tmp[len]       = {0};
    int n                   = readlink("/proc/self/exe", arr_tmp, len);
    if (NULL                != (p = strrchr(arr_tmp,'/')))
        *p = '\0';
    else
    {
        printf("wrong process path");
        std::string("");
    }
    return std::string(arr_tmp);
}
CameraNode::SetRes CameraNode::setExpo(const double expo_us)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = false;
  nRet              = MV_CC_SetFloatValue(hCamera, "ExposureTime", expo_us);
  result.successful = true;
  this->expo_us     = expo_us;
  return result;
}

CameraNode::SetRes CameraNode::setGain(const double gain_db)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = false;
  nRet              = MV_CC_SetFloatValue(hCamera, "Gain", gain_db);
  result.successful = true;
  this->gain_db     = gain_db;
  return result;
}

void CameraNode::declareParams()
{
  // Exposure time
  expo_us = this->declare_parameter<double>(Pname::exposure, 2000.0);
  RCLCPP_INFO(this->get_logger(), "Target Exposure time: %f", expo_us);

  // Gain
  gain_db = this->declare_parameter<double>(Pname::gain, 8.0);
  RCLCPP_INFO(this->get_logger(), "Target Gain: %f", gain_db);

  // CameraAcSn
  // camera_acsn_ = this->declare_parameter(Pname::acsn, "null");
  // RCLCPP_INFO(this->get_logger(), "Target Camera AcSn: (%s)", camera_acsn_.c_str());

  // CameraPrefix
  camera_namespace_ = this->declare_parameter(Pname::prefix, "null");
  RCLCPP_INFO(this->get_logger(), "Camera Prefix: %s", camera_namespace_.c_str());

  // CameraType
  std::string type = this->declare_parameter("Camera Type", "HK");
  RCLCPP_INFO(this->get_logger(), "Camera Type: %s", type.c_str());

  // FPS
  fps_ = this->declare_parameter<double>(Pname::fps, 200.0);
  RCLCPP_INFO(this->get_logger(), "FPS: %f", fps_);

  // transport strategy
  bool use_sensor_data_qos = this->declare_parameter("use_sensor_data_qos", false);
  qos = use_sensor_data_qos ? rmw_qos_profile_sensor_data : rmw_qos_profile_default;

  info_url_ = "file://" + pkg_path_ + "/camera_matrix/hik/" + camera_acsn_ + ".yaml";
}

CameraNode::~CameraNode()
{
  if (catpure_thread_.joinable())
  {
    catpure_thread_.join();
  }
  if (record_thread_.joinable())
  {
    record_thread_.join();
  }
  if (hCamera != nullptr)
  {
    MV_CC_StopGrabbing(hCamera);
    MV_CC_CloseDevice(hCamera);
    MV_CC_DestroyHandle(hCamera);
    hCamera = nullptr;
  }
}

CameraNode::SetRes CameraNode::parametersCallback(const std::vector<rclcpp::Parameter> & parameters)
{
  std::string paramName;
  for (const auto & param : parameters)
  {
    paramName = param.get_name();
    if (paramName == Pname::exposure) return setExpo(param.as_double());
    if (paramName == Pname::gain) return setGain(param.as_double());
  }
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = false;
  result.reason     = "Unknown parameter: " + paramName;
  return result;
}

}  // namespace rmCamera

#include "rclcpp_components/register_node_macro.hpp"
// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rmCamera::CameraNode)