#include "ros_camera/IRayCam.hpp"

namespace rmCamera
{
void CameraNode::onTrigger()
{
  auto t1= this->now();
  if(frame_ok.load(std::memory_order_acquire)||(t1-TimeStamp).nanoseconds()/1.0e6 > 20)
  {
    TimeStamp = this->now() + rclcpp::nanoseconds(int64(time_offset*1.0e6)); 
    ret = IMV_ExecuteCommandFeature(devHandle, "TriggerSoftware");
	  if (IMV_OK != ret)
    {
      RCLCPP_WARN(this->get_logger(),"IRay ERROR: TriggerSoftware Failed");
      fail_count_ ++;
    }
    t1_++;
    frame_ok = false;
  }

  if(fail_count_ > 20)
  {
    RCLCPP_ERROR(this->get_logger(), "IRay ERROR: Failed to get image buffer, exit!");
    rclcpp::shutdown();
  }
    
}

void CameraNode::grab(IMV_Frame* frame,unsigned char* frameBuf,rclcpp::Time &timeStamp)
{
  static IMV_PixelConvertParam stPixelConvertParam;
	memset(&stPixelConvertParam, 0, sizeof(stPixelConvertParam));
  camera_info_msg_.header.stamp = image_msg_.header.stamp = timeStamp;

  stPixelConvertParam.nWidth = frame->frameInfo.width;
  stPixelConvertParam.nHeight = frame->frameInfo.height;
  stPixelConvertParam.ePixelFormat = frame->frameInfo.pixelFormat;
  stPixelConvertParam.pSrcData = frame->pData;
  stPixelConvertParam.nSrcDataLen = frame->frameInfo.size;
  stPixelConvertParam.nPaddingX = frame->frameInfo.paddingX;
  stPixelConvertParam.nPaddingY = frame->frameInfo.paddingY;
  stPixelConvertParam.eBayerDemosaic = demosaicNearestNeighbor;
  stPixelConvertParam.eDstPixelFormat = convertFormat;
  stPixelConvertParam.pDstBuf = frameBuf;
  stPixelConvertParam.nDstBufSize = sizeof(unsigned char) * frame->frameInfo.width * frame->frameInfo.height * 3;
	ret = IMV_PixelConvert(devHandle, &stPixelConvertParam);
  if (ret != IMV_OK)
  {
    RCLCPP_WARN(this->get_logger(),"IRay ERROR: PixelConvert Failed");
    fail_count_ ++;
  }  
  camera_info_msg_.height = image_msg_.height = height_;
  camera_info_msg_.width = image_msg_.width = width_;
  image_msg_.step = image_msg_.width * 3;
  camera_pub_.publish(image_msg_, camera_info_msg_);
// debug
  fail_count_ = 0;
  if(debug_)
  {
    std_msgs::msg::Float64 hz;
    hz.data = 1/(timeStamp - TimeStamp0).seconds();
    TimeStamp0 = timeStamp;
    hz_->publish(hz);
  }
}

void CameraNode::onGetFrame(IMV_Frame* pFrame, void* pUser)
{
  CameraNode* pDev=static_cast<CameraNode*>(pUser);
  if (pFrame == NULL)
  {
    RCLCPP_WARN(pDev->get_logger(),"pFrame is NULL");
    pDev->fail_count_++;
  }
  pDev->t2_++;
  pDev->TimeStamp1 = pDev->TimeStamp;
  pDev->frame_ok = true;
  pDev->grab(pFrame,pDev->image_msg_.data.data(),pDev->TimeStamp1);
}

void CameraNode::sdkList()
{
    std::vector<std::string> res;
    ret = IMV_EnumDevices(&deviceInfoList, interfaceTypeAll);
    if (ret != IMV_OK ) 
    {
      RCLCPP_ERROR(this->get_logger(), ("IRay ERROR: Enumerate Failed," + std::to_string(ret)).c_str());
      rclcpp::shutdown();
    }
       
    for (unsigned int cameraIndex = 0; cameraIndex < deviceInfoList.nDevNum; cameraIndex++)
	  {
		  IMV_DeviceInfo*	pDevInfo = &deviceInfoList.pDevInfo[cameraIndex];
      res.emplace_back((const char*)pDevInfo->serialNumber);
    }
    int iCameraCounts = deviceInfoList.nDevNum;
    if (iCameraCounts == 0)  // 没有连接设备
    {
      RCLCPP_ERROR(this->get_logger(), "No CameraNode Find!");
      rclcpp::shutdown();
    } 
    RCLCPP_INFO(this->get_logger(), "IRay Find %ld Camera.",iCameraCounts);
    for(int i=0;i<res.size();i++)
      RCLCPP_INFO(this->get_logger(), "CameraNode: (%d,%s).", i, res[i].c_str());
}

void CameraNode::open(std::string& acsn)
{
  unsigned int cameraIndex = 0;
  if(acsn.length() > 0)
  {
    for (cameraIndex = 0; cameraIndex < deviceInfoList.nDevNum && cameraIndex < 10; cameraIndex++)
	  {
		  pDevInfo = &deviceInfoList.pDevInfo[cameraIndex];
      const std::string cameraAcSn = (const char*)pDevInfo->serialNumber;
      if (cameraAcSn == acsn)
        break;
    }
    if (cameraIndex >= deviceInfoList.nDevNum || cameraIndex >= 10)
    {
      RCLCPP_ERROR(this->get_logger(), "IRay ERROR: No corresponding AcSn found!");
      rclcpp::shutdown();
    }
  }
  else
  {
    cameraIndex = 0;
    pDevInfo = &deviceInfoList.pDevInfo[cameraIndex];
    acsn = (const char*)pDevInfo->serialNumber;
  }
  info_url_ = info_url_  + "iray/"+ acsn + ".yaml";
  ret = IMV_CreateHandle(&devHandle, modeByIndex, (void*)&cameraIndex);
  if (ret != IMV_OK ) 
  {
    RCLCPP_ERROR(this->get_logger(), ("CameraNodee ERROR: Create Handle Failed!" + std::to_string(ret)).c_str());
    rclcpp::shutdown();
  }
  ret = IMV_Open(devHandle);
  if (ret != IMV_OK ) 
  {
    RCLCPP_ERROR(this->get_logger(), ("CameraNodee ERROR: Open Device Failed!" + std::to_string(ret)).c_str());
    rclcpp::shutdown();
  }
  int64_t h,w;
  IMV_SetIntFeatureValue(devHandle, "Width", 1600);
  IMV_SetIntFeatureValue(devHandle, "Height", 1000);
  IMV_GetIntFeatureValue(devHandle, "Width", &w);
  IMV_GetIntFeatureValue(devHandle, "Height", &h);
	width_ = w;
	height_ = h;
  RCLCPP_INFO(this->get_logger(), "CameraNodee width %d height %d",width_,height_);
	//IMV_SetEnumFeatureSymbol(devHandle, "TriggerMode", "Off");
  IMV_SetEnumFeatureSymbol(devHandle, "TriggerSource", "Software");
  IMV_SetEnumFeatureSymbol(devHandle, "TriggerSelector", "FrameStart");
  IMV_SetEnumFeatureSymbol(devHandle, "TriggerMode", "On");

  IMV_SetEnumFeatureSymbol(devHandle, "ExposureAuto", "Off");
  IMV_SetEnumFeatureSymbol(devHandle, "GainSelector", "All");
  IMV_SetDoubleFeatureValue(devHandle,"BalanceRatio", 1.5);
  IMV_SetDoubleFeatureValue(devHandle, "ExposureTime", expo_us);
  IMV_SetDoubleFeatureValue(devHandle, "GainRaw", gain_db);
  IMV_SetDoubleFeatureValue(devHandle, "Gamma", 1);
  IMV_SetBoolFeatureValue(devHandle, "ReverseX", 0);
  IMV_SetStringFeatureValue(devHandle, "DeviceUserID", "Camera");
  IMV_StartGrabbing(devHandle);
}
void CameraNode::readCamInfo()
{
  if (camera_info_manager_->validateURL(info_url_))
  {
    camera_info_manager_->loadCameraInfo(info_url_);
    camera_info_msg_ = camera_info_manager_->getCameraInfo();
  }
  else
  {
    RCLCPP_WARN(this->get_logger(), "Invalid camera info URL: %s", info_url_.c_str());
  }
}
void CameraNode::declareParams()
{
    // debug
    debug_ = this->declare_parameter("debug",false);
    // Exposure time
    expo_us = this->declare_parameter<double>(Pname::exposure, 2000.0);
    RCLCPP_INFO(this->get_logger(), "Exposure time: %f", expo_us);
    // Gain
    gain_db = this->declare_parameter<double>(Pname::gain, 8.0);
    RCLCPP_INFO(this->get_logger(), "Gain: %f", gain_db);
    // CameraAcSn
    camera_acsn_ = this->declare_parameter(Pname::acsn, "");
    RCLCPP_INFO(this->get_logger(), "Camera AcSn: %s", camera_acsn_.c_str());
    // CameraPrefix
    camera_namespace_ = this->declare_parameter(Pname::prefix, "");
    RCLCPP_INFO(this->get_logger(), "Camera Prefix: %s", camera_namespace_.c_str());
    // CameraType

    // FPS
    fps = this->declare_parameter<double>(Pname::fps, 125.0);
    RCLCPP_INFO(this->get_logger(), "FPS: %f", fps);
    // transport strategy
    info_url_ = this->declare_parameter(Pname::info_url, "package://ros_camera/camera_matrix/");
    RCLCPP_INFO(this->get_logger(), "Camera Info: %s", info_url_.c_str());

    time_offset = this->declare_parameter<double>("time_offset",0.8);
    RCLCPP_INFO(this->get_logger(), "Time offset: %f", time_offset);
}

CameraNode::CameraNode(const rclcpp::NodeOptions& options) : Node("camera_node", options)
{
  RCLCPP_INFO(this->get_logger(), "Openning IRay Camera...");
  declareParams();

  sdkList();
  open(camera_acsn_);
  camera_info_manager_ = std::make_unique<camera_info_manager::CameraInfoManager>(this, camera_acsn_);
  readCamInfo();
  bool use_sensor_data_qos = this->declare_parameter("use_sensor_data_qos", false);
  auto qos = use_sensor_data_qos ? rmw_qos_profile_sensor_data : rmw_qos_profile_default;
  camera_pub_ = image_transport::create_camera_publisher(this, camera_namespace_ + Pname::topic, qos);

  image_msg_.data.resize(height_ * width_ * 3);
  image_msg_.header.frame_id = "camera";
  image_msg_.encoding = "bgr8";
  hz_ = this->create_publisher<std_msgs::msg::Float64>("/camera/hz", 10);
  int64 triggerGap = (1.0e9/(fps*2));
  params_callback_handle_ =
    this->add_on_set_parameters_callback(
      std::bind(&CameraNode::parametersCallback, this, std::placeholders::_1));
  TimeStamp = this->now();
  TimeStamp0 = this->now();
  SoftwareTrigger = this->create_wall_timer(
      std::chrono::nanoseconds(triggerGap),
      std::bind(&CameraNode::onTrigger, this));  
  IMV_ClearFrameBuffer(devHandle);
  ret = IMV_AttachGrabbing(devHandle, (IMV_FrameCallBack)onGetFrame, this);
}
CameraNode::~CameraNode(){
  if (devHandle != nullptr)
	{
    ret = IMV_StopGrabbing(devHandle);
    ret = IMV_Close(devHandle);// 关闭相机
		IMV_DestroyHandle(devHandle);// 销毁设备句柄
	}
}
CameraNode::setRes CameraNode::setExpo(const double expo)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = false;

  ret = IMV_SetDoubleFeatureValue(devHandle, "ExposureTime", expo);
  if (ret != IMV_OK ) 
    RCLCPP_ERROR(this->get_logger(), ("IRay Error At setExpo()," + std::to_string(ret)).c_str());
  result.successful = true;
  this->expo_us = expo_us;
  return result;
}

CameraNode::setRes CameraNode::setGain(const double gain)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = false;

  ret = IMV_SetDoubleFeatureValue(devHandle, "GainRaw", gain);
  if (ret != IMV_OK ) 
    RCLCPP_ERROR(this->get_logger(), ("IRay Error At setGain()," + std::to_string(ret)).c_str());
  result.successful = true;
  this->expo_us = expo_us;
  return result;
}
CameraNode::setRes CameraNode::setOffset(const double offset)
{
  rcl_interfaces::msg::SetParametersResult result;
  time_offset = this->get_parameter("camera_offset").as_double();
  RCLCPP_INFO(this->get_logger(), "Set offset: %lf", time_offset);
  result.successful = true;
  return result;
}
CameraNode::setRes CameraNode::parametersCallback(
  const std::vector<rclcpp::Parameter>& parameters)
{
  std::string paramName;
  for (const auto& param : parameters)
  {
    paramName = param.get_name();
    if (paramName == Pname::exposure)
      return setExpo(param.as_double());
    if (paramName == Pname::gain)
      return setGain(param.as_double());
    if(paramName == "camera_offset")
      return setOffset(param.as_double());
  }
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = false;
  result.reason = "Unknown parameter: " + paramName;
  return result;
}
}

#include "rclcpp_components/register_node_macro.hpp"
// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
RCLCPP_COMPONENTS_REGISTER_NODE(rmCamera::CameraNode)