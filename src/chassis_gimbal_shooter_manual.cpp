//
// Created by peter on 2021/7/22.
//

#include "rm_manual/chassis_gimbal_shooter_manual.h"

namespace rm_manual
{
ChassisGimbalShooterManual::ChassisGimbalShooterManual(ros::NodeHandle& nh, ros::NodeHandle& nh_referee)
  : ChassisGimbalManual(nh, nh_referee)
{
  ballistic_pitch_step_ = getParam(nh, "ballistic_pitch_step", 0.01);
  ballistic_yaw_step_ = getParam(nh, "ballistic_yaw_step", 0.01);
  deploy_pitch_ = getParam(nh, "deploy_pitch", 0.0);
  deploy_yaw_ = getParam(nh, "deploy_yaw", 0.0);
  wheel_online_sub_ = nh.subscribe<rm_ecat_msgs::RmEcatStandardSlaveReadings>(
      "/rm_ecat_hw/rm_readings", 10, &ChassisGimbalShooterManual::wheelsOnlineCallback, this);
  ros::NodeHandle shooter_nh(nh, "shooter");
  shooter_cmd_sender_ = new rm_common::ShooterCommandSender(shooter_nh);
  if (nh.hasParam("camera"))
  {
    ros::NodeHandle camera_nh(nh, "camera");
    camera_switch_cmd_sender_ = new rm_common::CameraSwitchCommandSender(camera_nh);
  }
  if (nh.hasParam("scope"))
  {
    ros::NodeHandle scope_nh(nh, "scope");
    scope_cmd_sender_ = new rm_common::JointPositionBinaryCommandSender(scope_nh);
  }
  if (nh.hasParam("image_transmission"))
  {
    ros::NodeHandle image_transmission_nh(nh, "image_transmission");
    image_transmission_cmd_sender_ = new rm_common::JointPositionBinaryCommandSender(image_transmission_nh);
    scale_ = getParam(image_transmission_nh, "position_scale", 1);
  }
  if (nh.hasParam("ballistic_solver_request"))
  {
    ros::NodeHandle ballistic_solver_request_nh(nh, "ballistic_solver_request");
    ballistic_solver_request_cmd_sender_ =
        new rm_common::BallisticSolverRequestCommandSender(ballistic_solver_request_nh);
  }
  if (nh.hasParam("ActiveSuspension"))
  {
    ros::NodeHandle active_sus_nh(nh, "ActiveSuspension");
    chassis_active_sus_cmd_sender_ = new rm_common::ChassisActiveSuspensionCommandSender(active_sus_nh);
  }

  ros::NodeHandle detection_switch_nh(nh, "detection_switch");
  switch_detection_srv_ = new rm_common::SwitchDetectionCaller(detection_switch_nh);
  ros::NodeHandle detection_switch_left_nh(nh, "detection_switch_left");
  switch_detection_left_srv_ = new rm_common::SwitchDetectionCaller(detection_switch_left_nh);
  ros::NodeHandle armor_target_switch_nh(nh, "armor_target_switch");
  switch_armor_target_srv_ = new rm_common::SwitchDetectionCaller(armor_target_switch_nh);
  ros::NodeHandle relocate_nh(nh, "relocate");
  relocate_srv_ = new rm_common::ServiceCallerBase<std_srvs::Empty>(relocate_nh);
  ros::NodeHandle tracker_reset_nh(nh, "reset_tracker");
  tracker_reset_srv_ = new rm_common::TrackerResetServiceCaller(tracker_reset_nh);
  ros::NodeHandle color_change_nh(nh, "change_color");
  color_change_srv_ = new rm_common::ColorChangeServiceCaller(color_change_nh);

  XmlRpc::XmlRpcValue shooter_calibration_rpc, gimbal_calibration_rpc, chassis_calibration_rpc, rpc_value;
  nh.getParam("shooter_calibration", shooter_calibration_rpc);
  shooter_calibration_ = new rm_common::CalibrationQueue(shooter_calibration_rpc, nh, controller_manager_);
  nh.getParam("gimbal_calibration", gimbal_calibration_rpc);
  gimbal_calibration_ = new rm_common::CalibrationQueue(gimbal_calibration_rpc, nh, controller_manager_);
  nh.getParam("chassis_calibration", chassis_calibration_rpc);
  chassis_calibration_ = new rm_common::CalibrationQueue(chassis_calibration_rpc, nh, controller_manager_);

  if (!nh.getParam("chassis_motor", rpc_value))
    ROS_WARN("chassis_motor no defined (namespace: %s)", nh.getNamespace().c_str());
  else
  {
    for (int i = 0; i < rpc_value.size(); i++)
      chassis_motor_.push_back(rpc_value[i]);
    wheels_online_state_.resize(chassis_motor_.size(), true);
  }

  shooter_power_on_event_.setRising(boost::bind(&ChassisGimbalShooterManual::shooterOutputOn, this));
  self_inspection_event_.setRising(boost::bind(&ChassisGimbalShooterManual::selfInspectionStart, this));
  game_start_event_.setRising(boost::bind(&ChassisGimbalShooterManual::gameStart, this));
  left_switch_up_event_.setActiveHigh(boost::bind(&ChassisGimbalShooterManual::leftSwitchUpOn, this, _1));
  left_switch_up_event_.setFalling(boost::bind(&ChassisGimbalShooterManual::leftSwitchUpFall, this));
  left_switch_mid_event_.setActiveHigh(boost::bind(&ChassisGimbalShooterManual::leftSwitchMidOn, this, _1));
  e_event_.setEdge(boost::bind(&ChassisGimbalShooterManual::ePress, this),
                   boost::bind(&ChassisGimbalShooterManual::eRelease, this));
  c_event_.setRising(boost::bind(&ChassisGimbalShooterManual::cPress, this));
  b_event_.setEdge(boost::bind(&ChassisGimbalShooterManual::bPress, this),
                   boost::bind(&ChassisGimbalShooterManual::bRelease, this));
  x_event_.setEdge(boost::bind(&ChassisGimbalShooterManual::xPress, this),
                   boost::bind(&ChassisGimbalShooterManual::xRelease, this));
  r_event_.setRising(boost::bind(&ChassisGimbalShooterManual::rPress, this));
  g_event_.setRising(boost::bind(&ChassisGimbalShooterManual::gPress, this));
  v_event_.setRising(boost::bind(&ChassisGimbalShooterManual::vPress, this));
  z_event_.setRising(boost::bind(&ChassisGimbalShooterManual::zPress, this));
  q_event_.setRising(boost::bind(&ChassisGimbalShooterManual::qPress, this));
  ctrl_f_event_.setRising(boost::bind(&ChassisGimbalShooterManual::ctrlFPress, this));
  ctrl_v_event_.setRising(boost::bind(&ChassisGimbalShooterManual::ctrlVPress, this));
  ctrl_b_event_.setRising(boost::bind(&ChassisGimbalShooterManual::ctrlBPress, this));
  ctrl_q_event_.setRising(boost::bind(&ChassisGimbalShooterManual::ctrlQPress, this));
  ctrl_z_event_.setRising(boost::bind(&ChassisGimbalShooterManual::ctrlZPress, this));
  ctrl_c_event_.setRising(boost::bind(&ChassisGimbalShooterManual::ctrlCPress, this));
  ctrl_x_event_.setRising(boost::bind(&ChassisGimbalShooterManual::ctrlXPress, this));
  ctrl_r_event_.setRising(boost::bind(&ChassisGimbalShooterManual::ctrlRPress, this));
  shift_event_.setEdge(boost::bind(&ChassisGimbalShooterManual::shiftPress, this),
                       boost::bind(&ChassisGimbalShooterManual::shiftRelease, this));
  mouse_left_event_.setActiveHigh(boost::bind(&ChassisGimbalShooterManual::mouseLeftPress, this));
  mouse_left_event_.setFalling(boost::bind(&ChassisGimbalShooterManual::mouseLeftRelease, this));
  mouse_right_event_.setActiveHigh(boost::bind(&ChassisGimbalShooterManual::mouseRightPress, this));
  mouse_right_event_.setFalling(boost::bind(&ChassisGimbalShooterManual::mouseRightRelease, this));
  mouse_right_event_.setRising(boost::bind(&ChassisGimbalShooterManual::mouseRightRising, this));
}

void ChassisGimbalShooterManual::run()
{
  ChassisGimbalManual::run();
  chassis_calibration_->update(ros::Time::now());
  shooter_calibration_->update(ros::Time::now());
  gimbal_calibration_->update(ros::Time::now());
}

void ChassisGimbalShooterManual::ecatReconnected()
{
  ChassisGimbalManual::ecatReconnected();
  shooter_calibration_->reset();
  gimbal_calibration_->reset();
}

void ChassisGimbalShooterManual::checkReferee()
{
  manual_to_referee_pub_data_.power_limit_state = chassis_cmd_sender_->power_limit_->getState();
  manual_to_referee_pub_data_.start_burst_time = chassis_cmd_sender_->power_limit_->getStartBurstTime();
  manual_to_referee_pub_data_.shoot_frequency = shooter_cmd_sender_->getShootFrequency();
  manual_to_referee_pub_data_.gimbal_eject = gimbal_cmd_sender_->getEject();
  manual_to_referee_pub_data_.det_armor_target = switch_armor_target_srv_->getArmorTarget();
  manual_to_referee_pub_data_.det_color = switch_detection_srv_->getColor();
  manual_to_referee_pub_data_.det_exposure = switch_detection_srv_->getExposureLevel();
  manual_to_referee_pub_data_.stamp = ros::Time::now();
  checkWheelsOnline();
  ChassisGimbalManual::checkReferee();
}

void ChassisGimbalShooterManual::checkWheelsOnline()
{
  bool all_wheels_online = true, exist_wheel_online = false;
  for (auto wheel_status : wheels_online_state_)
  {
    if (wheel_status)
      exist_wheel_online = true;
  }
  if (!exist_wheel_online)
    all_wheel_offline_ = true;
  if (all_wheel_offline_ && exist_wheel_online)
  {
    last_wheels_power_time_ = ros::Time::now();
    all_wheel_offline_ = false;
  }
  if (ros::Time::now() - last_wheels_power_time_ < ros::Duration(3.0))
  {
    for (auto wheel_status : wheels_online_state_)
    {
      if (!wheel_status)
        all_wheels_online = false;
    }
  }
  if (!all_wheels_online)
    wheels_offline_ = true;
  else if (wheels_offline_)
    wheels_offline_ = false;
}

void ChassisGimbalShooterManual::checkKeyboard(const rm_msgs::DbusData::ConstPtr& dbus_data)
{
  ChassisGimbalManual::checkKeyboard(dbus_data);
  e_event_.update(dbus_data->key_e & !dbus_data->key_ctrl);
  c_event_.update((!dbus_data->key_ctrl) & dbus_data->key_c);
  g_event_.update(dbus_data->key_g & !dbus_data->key_ctrl);
  q_event_.update((!dbus_data->key_ctrl) & dbus_data->key_q);
  b_event_.update((!dbus_data->key_ctrl && !dbus_data->key_shift) & dbus_data->key_b);
  x_event_.update(dbus_data->key_x & !dbus_data->key_ctrl);
  r_event_.update((!dbus_data->key_ctrl) & dbus_data->key_r);
  v_event_.update((!dbus_data->key_ctrl) & dbus_data->key_v);
  z_event_.update((!dbus_data->key_ctrl) & dbus_data->key_z);
  ctrl_f_event_.update(dbus_data->key_f & dbus_data->key_ctrl);
  ctrl_v_event_.update(dbus_data->key_ctrl & dbus_data->key_v);
  ctrl_b_event_.update(dbus_data->key_ctrl & dbus_data->key_b & !dbus_data->key_shift);
  ctrl_q_event_.update(dbus_data->key_ctrl & dbus_data->key_q);
  ctrl_r_event_.update(dbus_data->key_ctrl & dbus_data->key_r);
  ctrl_z_event_.update(dbus_data->key_ctrl & dbus_data->key_z);
  ctrl_c_event_.update(dbus_data->key_ctrl & dbus_data->key_c);
  ctrl_x_event_.update(dbus_data->key_ctrl & dbus_data->key_x);
  shift_event_.update(dbus_data->key_shift & !dbus_data->key_ctrl);
  mouse_left_event_.update(dbus_data->p_l & !dbus_data->key_ctrl);
  mouse_right_event_.update(dbus_data->p_r & !dbus_data->key_ctrl);
}

void ChassisGimbalShooterManual::gameRobotStatusCallback(const rm_msgs::GameRobotStatus::ConstPtr& data)
{
  ChassisGimbalManual::gameRobotStatusCallback(data);
  shooter_cmd_sender_->updateGameRobotStatus(*data);
}

void ChassisGimbalShooterManual::powerHeatDataCallback(const rm_msgs::PowerHeatData::ConstPtr& data)
{
  ChassisGimbalManual::powerHeatDataCallback(data);
  shooter_cmd_sender_->updatePowerHeatData(*data);
}

void ChassisGimbalShooterManual::dbusDataCallback(const rm_msgs::DbusData::ConstPtr& data)
{
  ChassisGimbalManual::dbusDataCallback(data);
  chassis_cmd_sender_->updateRefereeStatus(referee_is_online_);
  shooter_cmd_sender_->updateRefereeStatus(referee_is_online_);
}

void ChassisGimbalShooterManual::gameStatusCallback(const rm_msgs::GameStatus::ConstPtr& data)
{
  ChassisGimbalManual::gameStatusCallback(data);
  self_inspection_event_.update(data->game_progress == 2);
  game_start_event_.update(data->game_progress == 4);
}

void ChassisGimbalShooterManual::gimbalDesErrorCallback(const rm_msgs::GimbalDesError::ConstPtr& data)
{
  ChassisGimbalManual::gimbalDesErrorCallback(data);
  shooter_cmd_sender_->updateGimbalDesError(*data);
}

void ChassisGimbalShooterManual::shootBeforehandCmdCallback(const rm_msgs::ShootBeforehandCmd ::ConstPtr& data)
{
  ChassisGimbalManual::shootBeforehandCmdCallback(data);
  shooter_cmd_sender_->updateShootBeforehandCmd(*data);
}

void ChassisGimbalShooterManual::trackCallback(const rm_msgs::TrackData::ConstPtr& data)
{
  ChassisGimbalManual::trackCallback(data);
  shooter_cmd_sender_->updateTrackData(*data);
  vel_cmd_sender_->updateTrackData(*data);
}

void ChassisGimbalShooterManual::suggestFireCallback(const std_msgs::Bool::ConstPtr& data)
{
  ManualBase::suggestFireCallback(data);
  shooter_cmd_sender_->updateSuggestFireData(*data);
}

void ChassisGimbalShooterManual::shootDataCallback(const rm_msgs::ShootData::ConstPtr& data)
{
  ChassisGimbalManual::shootDataCallback(data);
  if (referee_is_online_ && !use_scope_)
    shooter_cmd_sender_->updateShootData(*data);
}

void ChassisGimbalShooterManual::ballisticSolutionCallback(const std_msgs::Float32MultiArray::ConstPtr& data)
{
  ballistic_solution_ = *data;
}

void ChassisGimbalShooterManual::protectStateCallback(const std_msgs::Bool::ConstPtr& data)
{
  protect_state_ = data->data;
}

void ChassisGimbalShooterManual::sendCommand(const ros::Time& time)
{
  ChassisGimbalManual::sendCommand(time);
  shooter_cmd_sender_->sendCommand(time);
  if (chassis_active_sus_cmd_sender_)
    chassis_active_sus_cmd_sender_->sendCommand(time);
  if (camera_switch_cmd_sender_)
    camera_switch_cmd_sender_->sendCommand(time);
  if (ballistic_solver_request_cmd_sender_)
    ballistic_solver_request_cmd_sender_->sendCommand(time);
  if (scope_cmd_sender_)
  {
    if (!use_scope_)
      scope_cmd_sender_->off();
    else
      scope_cmd_sender_->on();
    scope_cmd_sender_->sendCommand(time);
  }
  if (image_transmission_cmd_sender_)
  {
    image_transmission_cmd_sender_->sendCommand(time);
  }
  // Avoid deploy state in non-deploy mode
  if (deployed_ && (state_ != PC || chassis_cmd_sender_->getMsg()->mode != rm_msgs::ChassisCmd::RAW ||
                    gimbal_cmd_sender_->getMsg()->mode != rm_msgs::GimbalCmd::TRAJ))
  {
    shooter_cmd_sender_->setDeployState(false);
    shooter_cmd_sender_->setDeployAllowFireFlag(false);
    gimbal_cmd_sender_->setMode(rm_msgs::GimbalCmd ::RATE);
    chassis_cmd_sender_->setMode(rm_msgs::ChassisCmd::FOLLOW);
    if (image_transmission_cmd_sender_)
      image_transmission_cmd_sender_->off();
    deployed_ = false;
  }
}

void ChassisGimbalShooterManual::wheelsOnlineCallback(const rm_ecat_msgs::RmEcatStandardSlaveReadings::ConstPtr& data)
{
  updateWheelsState(data, chassis_motor_);
}

void ChassisGimbalShooterManual::updateWheelsState(const rm_ecat_msgs::RmEcatStandardSlaveReadings::ConstPtr& data,
                                                   const std::vector<std::string>& chassis_motor)
{
  std::unordered_map<std::string, size_t> wheel_index_map;
  for (size_t i = 0; i < chassis_motor.size(); ++i)
    wheel_index_map[chassis_motor[i]] = i;

  for (const auto& reading : data->readings)
  {
    for (size_t i = 0; i < reading.names.size(); ++i)
    {
      const auto& name = reading.names[i];
      const auto it = wheel_index_map.find(name);
      if (it == wheel_index_map.end())
        continue;
      wheels_online_state_[it->second] = reading.isOnline[i];
    }
  }
}

void ChassisGimbalShooterManual::remoteControlTurnOff()
{
  ChassisGimbalManual::remoteControlTurnOff();
  shooter_cmd_sender_->setZero();
  shooter_calibration_->stop();
  gimbal_calibration_->stop();
  chassis_calibration_->stop();
  use_scope_ = false;
  deployed_ = false;
}

void ChassisGimbalShooterManual::remoteControlTurnOn()
{
  ChassisGimbalManual::remoteControlTurnOn();
  shooter_calibration_->stopController();
  gimbal_calibration_->stopController();
  chassis_calibration_->stopController();
  gimbal_cmd_sender_->setMode(rm_msgs::GimbalCmd::RATE);
  setChassisMode(rm_msgs::ChassisCmd::FOLLOW);
  std::string robot_color = robot_id_ >= 100 ? "blue" : "red";
  switch_detection_srv_->setEnemyColor(robot_id_, robot_color);
  if (robot_id_ == rm_msgs::GameRobotStatus::BLUE_HERO || robot_id_ == rm_msgs::GameRobotStatus::RED_HERO)
    shooter_cmd_sender_->setHeroState(true);
}

void ChassisGimbalShooterManual::robotDie()
{
  ManualBase::robotDie();
  shooter_cmd_sender_->setMode(rm_msgs::ShootCmd::STOP);
  use_scope_ = false;
}

void ChassisGimbalShooterManual::chassisOutputOn()
{
  ChassisGimbalManual::chassisOutputOn();
  chassis_cmd_sender_->power_limit_->updateState(rm_common::PowerLimit::CHARGE);
  chassis_calibration_->reset();
}

void ChassisGimbalShooterManual::shooterOutputOn()
{
  ChassisGimbalManual::shooterOutputOn();
  shooter_cmd_sender_->setMode(rm_msgs::ShootCmd::STOP);
  shooter_calibration_->reset();
}

void ChassisGimbalShooterManual::gimbalOutputOn()
{
  ChassisGimbalManual::gimbalOutputOn();
  gimbal_calibration_->reset();
}

void ChassisGimbalShooterManual::updateRc(const rm_msgs::DbusData::ConstPtr& dbus_data)
{
  ChassisGimbalManual::updateRc(dbus_data);
  if (std::abs(dbus_data->wheel) > 0.01)
  {
    setChassisMode(rm_msgs::ChassisCmd::RAW);
  }
  else
  {
    setChassisMode(rm_msgs::ChassisCmd::FOLLOW);
  }
  vel_cmd_sender_->setAngularZVel((std::abs(dbus_data->ch_r_y) > 0.01 || std::abs(dbus_data->ch_r_x) > 0.01) ?
                                      dbus_data->wheel * gyro_rotate_reduction_ :
                                      dbus_data->wheel);
  vel_cmd_sender_->setLinearXVel(is_gyro_ ? dbus_data->ch_r_y * gyro_move_reduction_ :
                                            dbus_data->ch_r_y * speed_change_scale_);
  vel_cmd_sender_->setLinearYVel(is_gyro_ ? -dbus_data->ch_r_x * gyro_move_reduction_ :
                                            -dbus_data->ch_r_x * speed_change_scale_);

  if (shooter_cmd_sender_->getMsg()->mode != rm_msgs::ShootCmd::STOP)
    gimbal_cmd_sender_->setBulletSpeed(shooter_cmd_sender_->getSpeed());
}

void ChassisGimbalShooterManual::updatePc(const rm_msgs::DbusData::ConstPtr& dbus_data)
{
  ChassisGimbalManual::updatePc(dbus_data);
  if (chassis_cmd_sender_->power_limit_->getState() != rm_common::PowerLimit::BURST && !is_gyro_ && !is_balance_)
  {  // Capacitor enter fast charge when chassis stop.
    if (!dbus_data->key_shift && chassis_cmd_sender_->getMsg()->mode == rm_msgs::ChassisCmd::FOLLOW &&
        std::sqrt(std::pow(vel_cmd_sender_->getMsg()->linear.x, 2) + std::pow(vel_cmd_sender_->getMsg()->linear.y, 2)) >
            0.0)
      chassis_cmd_sender_->power_limit_->updateState(rm_common::PowerLimit::NORMAL);
    else if (chassis_power_ < 6.0 && chassis_cmd_sender_->getMsg()->mode == rm_msgs::ChassisCmd::FOLLOW)
      chassis_cmd_sender_->power_limit_->updateState(rm_common::PowerLimit::CHARGE);
  }
  if (gimbal_cmd_sender_->getMsg()->mode == rm_msgs::GimbalCmd::TRAJ && deployed_)
  {
    // Avoid mistaken fire.
    if (!dbus_data->key_f)
    {
      if (shooter_cmd_sender_->getMsg()->mode == rm_msgs::ShootCmd::PUSH)
        shooter_cmd_sender_->setMode(rm_msgs::ShootCmd::READY);
      shooter_cmd_sender_->setDeployAllowFireFlag(false);
    }
    else
    {
      shooter_cmd_sender_->setDeployAllowFireFlag(true);
    }
    if (dbus_data->key_ctrl)
    {
      ballistic_yaw_ += traj_scale_ * gimbal_cmd_sender_->getMsg()->rate_yaw * ros::Duration(0.01).toSec();
      ballistic_pitch_ += traj_scale_ * gimbal_cmd_sender_->getMsg()->rate_pitch * ros::Duration(0.01).toSec();
    }
    gimbal_cmd_sender_->setGimbalTraj(ballistic_yaw_, ballistic_pitch_);
  }
  if (protect_state_ && chassis_active_sus_cmd_sender_)
  {
    chassis_active_sus_cmd_sender_->setMode(rm_msgs::ChassisActiveSusCmd::UP);
  }
}

void ChassisGimbalShooterManual::rightSwitchDownRise()
{
  ChassisGimbalManual::rightSwitchDownRise();
  chassis_cmd_sender_->power_limit_->updateState(rm_common::PowerLimit::NORMAL);
  shooter_cmd_sender_->setMode(rm_msgs::ShootCmd::STOP);
}

void ChassisGimbalShooterManual::rightSwitchMidRise()
{
  ChassisGimbalManual::rightSwitchMidRise();
  chassis_cmd_sender_->power_limit_->updateState(rm_common::PowerLimit::BURST);
  shooter_cmd_sender_->setMode(rm_msgs::ShootCmd::STOP);
}

void ChassisGimbalShooterManual::rightSwitchUpRise()
{
  ChassisGimbalManual::rightSwitchUpRise();
  chassis_cmd_sender_->power_limit_->updateState(rm_common::PowerLimit::CHARGE);
  shooter_cmd_sender_->setMode(rm_msgs::ShootCmd::STOP);
}

void ChassisGimbalShooterManual::leftSwitchDownRise()
{
  ChassisGimbalManual::leftSwitchDownRise();
  gimbal_cmd_sender_->setMode(rm_msgs::GimbalCmd::RATE);
  shooter_cmd_sender_->setMode(rm_msgs::ShootCmd::STOP);
}

void ChassisGimbalShooterManual::leftSwitchMidRise()
{
  ChassisGimbalManual::leftSwitchMidRise();
  shooter_cmd_sender_->setMode(rm_msgs::ShootCmd::READY);
}

void ChassisGimbalShooterManual::leftSwitchMidOn(ros::Duration duration)
{
  if (track_data_.tracking == 0)
    gimbal_cmd_sender_->setMode(rm_msgs::GimbalCmd::RATE);
  else
    gimbal_cmd_sender_->setMode(rm_msgs::GimbalCmd::TRACK);
}

void ChassisGimbalShooterManual::leftSwitchUpRise()
{
  ChassisGimbalManual::leftSwitchUpRise();
  gimbal_cmd_sender_->setMode(rm_msgs::GimbalCmd::TRACK);
  last_shoot_freq_ = shooter_cmd_sender_->getShootFrequency();
}

void ChassisGimbalShooterManual::leftSwitchUpFall()
{
  shooter_cmd_sender_->setShootFrequency(last_shoot_freq_);
}

void ChassisGimbalShooterManual::leftSwitchUpOn(ros::Duration duration)
{
  if (track_data_.tracking == 0)
    gimbal_cmd_sender_->setMode(rm_msgs::GimbalCmd::RATE);
  else
    gimbal_cmd_sender_->setMode(rm_msgs::GimbalCmd::TRACK);
  if (duration > ros::Duration(1.))
  {
    shooter_cmd_sender_->setShootFrequency(last_shoot_freq_);
    shooter_cmd_sender_->setMode(rm_msgs::ShootCmd::PUSH);
    shooter_cmd_sender_->checkError(ros::Time::now());
  }
  else if (duration < ros::Duration(0.02))
  {
    shooter_cmd_sender_->setShootFrequency(rm_common::HeatLimit::MINIMAL);
    shooter_cmd_sender_->setMode(rm_msgs::ShootCmd::PUSH);
    shooter_cmd_sender_->checkError(ros::Time::now());
  }
  else
    shooter_cmd_sender_->setMode(rm_msgs::ShootCmd::READY);
}

void ChassisGimbalShooterManual::mouseLeftPress()
{
  if (shooter_cmd_sender_->getMsg()->mode == rm_msgs::ShootCmd::STOP)
  {
    shooter_cmd_sender_->setMode(rm_msgs::ShootCmd::READY);
    prepare_shoot_ = false;
  }
  if (mouse_right_event_.getState())
  {
    if (track_data_.tracking == 1)
    {
      if (shooter_cmd_sender_->getMsg()->mode != rm_msgs::ShootCmd::STOP)
      {
        shooter_cmd_sender_->setMode(rm_msgs::ShootCmd::PUSH);
        shooter_cmd_sender_->checkError(ros::Time::now());
      }
    }
    else if (shooter_cmd_sender_->getMsg()->mode != rm_msgs::ShootCmd::STOP)
      shooter_cmd_sender_->setMode(rm_msgs::ShootCmd::READY);
  }
  else if (prepare_shoot_)
  {
    shooter_cmd_sender_->setMode(rm_msgs::ShootCmd::PUSH);
  }
}

void ChassisGimbalShooterManual::mouseRightPress()
{
  if (deployed_)
    return;
  if (track_data_.tracking == 0)
    gimbal_cmd_sender_->setMode(rm_msgs::GimbalCmd::RATE);
  else
  {
    gimbal_cmd_sender_->setMode(rm_msgs::GimbalCmd::TRACK);
    gimbal_cmd_sender_->setBulletSpeed(shooter_cmd_sender_->getSpeed());
  }
}

void ChassisGimbalShooterManual::mouseRightRising()
{
  tracker_reset_srv_->reset();
}
void ChassisGimbalShooterManual::ePress()
{
  switch_armor_target_srv_->setArmorTargetType(rm_msgs::StatusChangeRequest::ARMOR_OUTPOST_BASE);
  switch_armor_target_srv_->callService();
  shooter_cmd_sender_->setArmorType(switch_armor_target_srv_->getArmorTarget());
}

void ChassisGimbalShooterManual::eRelease()
{
  switch_armor_target_srv_->setArmorTargetType(rm_msgs::StatusChangeRequest::ARMOR_ALL);
  switch_armor_target_srv_->callService();
  shooter_cmd_sender_->setArmorType(switch_armor_target_srv_->getArmorTarget());
}

void ChassisGimbalShooterManual::cPress()
{
  if (deployed_)
    return;
  if (is_gyro_)
  {
    setChassisMode(rm_msgs::ChassisCmd::FOLLOW);
    chassis_cmd_sender_->power_limit_->updateState(rm_common::PowerLimit::NORMAL);
  }
  else
  {
    setChassisMode(rm_msgs::ChassisCmd::RAW);
    chassis_cmd_sender_->power_limit_->updateState(rm_common::PowerLimit::BURST);
  }
}

void ChassisGimbalShooterManual::bPress()
{
  last_ballistic_solution_request_time_ = ros::Time::now();
  if (ballistic_solver_request_cmd_sender_)
    ballistic_solver_request_cmd_sender_->setBallisticSolverRequest(true);
}

void ChassisGimbalShooterManual::bRelease()
{
  if (ballistic_solver_request_cmd_sender_)
    ballistic_solver_request_cmd_sender_->setBallisticSolverRequest(false);
}

void ChassisGimbalShooterManual::rPress()
{
  if (scope_cmd_sender_)
  {
    use_scope_ = !scope_cmd_sender_->getState();
    if (use_scope_)
      gimbal_cmd_sender_->setEject(true);
    else
    {
      gimbal_cmd_sender_->setEject(false);
    }
  }
}

void ChassisGimbalShooterManual::gPress()
{
  shooter_cmd_sender_->dropSpeed();
}

void ChassisGimbalShooterManual::wPress()
{
  if (deployed_)
    ballistic_pitch_ -= ballistic_pitch_step_;
  else
  {
    ChassisGimbalManual::wPress();
    if ((robot_id_ == rm_msgs::GameRobotStatus::BLUE_HERO || robot_id_ == rm_msgs::GameRobotStatus::RED_HERO) &&
        (gimbal_cmd_sender_->getEject() && !use_scope_))
    {
      gimbal_cmd_sender_->setEject(false);
      manual_to_referee_pub_data_.hero_eject_flag = gimbal_cmd_sender_->getEject();
      setChassisMode(rm_msgs::ChassisCmd::FOLLOW);
      gimbal_cmd_sender_->setMode(rm_msgs::GimbalCmd::RATE);
      chassis_cmd_sender_->power_limit_->updateState(rm_common::PowerLimit::NORMAL);
    }
  }
}

void ChassisGimbalShooterManual::aPress()
{
  if (deployed_)
    ballistic_yaw_ += ballistic_yaw_step_;
  else
  {
    ChassisGimbalManual::aPress();
    if ((robot_id_ == rm_msgs::GameRobotStatus::BLUE_HERO || robot_id_ == rm_msgs::GameRobotStatus::RED_HERO) &&
        (gimbal_cmd_sender_->getEject() && !use_scope_))
    {
      gimbal_cmd_sender_->setEject(false);
      manual_to_referee_pub_data_.hero_eject_flag = gimbal_cmd_sender_->getEject();
      setChassisMode(rm_msgs::ChassisCmd::FOLLOW);
      gimbal_cmd_sender_->setMode(rm_msgs::GimbalCmd::RATE);
      chassis_cmd_sender_->power_limit_->updateState(rm_common::PowerLimit::NORMAL);
    }
  }
}

void ChassisGimbalShooterManual::sPress()
{
  if (deployed_)
    ballistic_pitch_ += ballistic_pitch_step_;
  else
  {
    ChassisGimbalManual::sPress();
    if ((robot_id_ == rm_msgs::GameRobotStatus::BLUE_HERO || robot_id_ == rm_msgs::GameRobotStatus::RED_HERO) &&
        (gimbal_cmd_sender_->getEject() && !use_scope_))
    {
      gimbal_cmd_sender_->setEject(false);
      manual_to_referee_pub_data_.hero_eject_flag = gimbal_cmd_sender_->getEject();
      setChassisMode(rm_msgs::ChassisCmd::FOLLOW);
      gimbal_cmd_sender_->setMode(rm_msgs::GimbalCmd::RATE);
      chassis_cmd_sender_->power_limit_->updateState(rm_common::PowerLimit::NORMAL);
    }
  }
}

void ChassisGimbalShooterManual::dPress()
{
  if (deployed_)
    ballistic_yaw_ -= ballistic_yaw_step_;
  else
  {
    ChassisGimbalManual::dPress();
    if ((robot_id_ == rm_msgs::GameRobotStatus::BLUE_HERO || robot_id_ == rm_msgs::GameRobotStatus::RED_HERO) &&
        (gimbal_cmd_sender_->getEject() && !use_scope_))
    {
      gimbal_cmd_sender_->setEject(false);
      manual_to_referee_pub_data_.hero_eject_flag = gimbal_cmd_sender_->getEject();
      setChassisMode(rm_msgs::ChassisCmd::FOLLOW);
      gimbal_cmd_sender_->setMode(rm_msgs::GimbalCmd::RATE);
      chassis_cmd_sender_->power_limit_->updateState(rm_common::PowerLimit::NORMAL);
    }
  }
}

void ChassisGimbalShooterManual::wRelease()
{
  if (!deployed_)
  {
    if (!use_scope_)
    {
      ChassisGimbalManual::wRelease();
      vel_cmd_sender_->setAngularZVel(is_gyro_ ? 1 : 0);
    }
  }
}
void ChassisGimbalShooterManual::aRelease()
{
  if (!deployed_)
  {
    if (!use_scope_)
    {
      ChassisGimbalManual::aRelease();
      vel_cmd_sender_->setAngularZVel(is_gyro_ ? 1 : 0);
    }
  }
}
void ChassisGimbalShooterManual::sRelease()
{
  if (!deployed_)
  {
    if (!use_scope_)
    {
      ChassisGimbalManual::sRelease();
      vel_cmd_sender_->setAngularZVel(is_gyro_ ? 1 : 0);
    }
  }
}
void ChassisGimbalShooterManual::dRelease()
{
  if (!deployed_)
  {
    if (!use_scope_)
    {
      ChassisGimbalManual::dRelease();
      vel_cmd_sender_->setAngularZVel(is_gyro_ ? 1 : 0);
    }
  }
}
void ChassisGimbalShooterManual::wPressing()
{
  if (!deployed_)
  {
    if (!use_scope_)
    {
      ChassisGimbalManual::wPressing();
      vel_cmd_sender_->setAngularZVel(is_gyro_ ? gyro_rotate_reduction_ : 0);
    }
  }
}

void ChassisGimbalShooterManual::aPressing()
{
  if (!deployed_)
  {
    if (!use_scope_)
    {
      ChassisGimbalManual::aPressing();
      vel_cmd_sender_->setAngularZVel(is_gyro_ ? gyro_rotate_reduction_ : 0);
    }
  }
}

void ChassisGimbalShooterManual::sPressing()
{
  if (!deployed_)
  {
    if (!use_scope_)
    {
      ChassisGimbalManual::sPressing();
      vel_cmd_sender_->setAngularZVel(is_gyro_ ? gyro_rotate_reduction_ : 0);
    }
  }
}

void ChassisGimbalShooterManual::dPressing()
{
  if (!deployed_)
  {
    if (!use_scope_)
    {
      ChassisGimbalManual::dPressing();
      vel_cmd_sender_->setAngularZVel(is_gyro_ ? gyro_rotate_reduction_ : 0);
    }
  }
}

void ChassisGimbalShooterManual::xPress()
{
  double roll{}, pitch{}, yaw{};
  try
  {
    quatToRPY(tf_buffer_.lookupTransform("base_link", "yaw", ros::Time(0)).transform.rotation, roll, pitch, yaw);
  }
  catch (tf2::TransformException& ex)
  {
    ROS_WARN("%s", ex.what());
  }
  gimbal_cmd_sender_->setGimbalTrajFrameId("base_link");
  gimbal_cmd_sender_->setMode(rm_msgs::GimbalCmd::TRAJ);
  gimbal_cmd_sender_->setGimbalTraj(yaw + M_PI, pitch);
}

void ChassisGimbalShooterManual::xRelease()
{
  if (deployed_)
    return;
  gimbal_cmd_sender_->setMode(rm_msgs::GimbalCmd::RATE);
}

void ChassisGimbalShooterManual::vPress()
{
  shooter_cmd_sender_->raiseSpeed();
}

void ChassisGimbalShooterManual::qPress()
{
  if (!chassis_active_sus_cmd_sender_)
    return;
  if (chassis_active_sus_cmd_sender_->getMsg()->mode == rm_msgs::ChassisActiveSusCmd::DOWN && !deployed_)
  {
    chassis_active_sus_cmd_sender_->setMode(rm_msgs::ChassisActiveSusCmd::MID);
  }
  else if (chassis_active_sus_cmd_sender_->getMsg()->mode == rm_msgs::ChassisActiveSusCmd::MID && !deployed_)
  {
    chassis_active_sus_cmd_sender_->setMode(rm_msgs::ChassisActiveSusCmd::UP);
  }
  else if (chassis_active_sus_cmd_sender_->getMsg()->mode == rm_msgs::ChassisActiveSusCmd::UP && !deployed_)
  {
    chassis_active_sus_cmd_sender_->setMode(rm_msgs::ChassisActiveSusCmd::DOWN);
  }
  chassis_active_sus_cmd_sender_->setLegSwitchTime(ros::Time::now());
  chassis_cmd_sender_->power_limit_->setUpstairsPower(
      (chassis_active_sus_cmd_sender_->getLegMode() == rm_msgs::ChassisActiveSusCmd::MID ||
       chassis_active_sus_cmd_sender_->getLegMode() == rm_msgs::ChassisActiveSusCmd::UP));
}

void ChassisGimbalShooterManual::zPress()
{
  if (chassis_cmd_sender_->getMsg()->mode != rm_msgs::ChassisCmd::RAW && !deployed_)
  {
    if ((ros::Time::now() - last_ballistic_solution_request_time_).toSec() < 3.0 && ballistic_solution_.data.size() >= 2)
    {
      ballistic_yaw_ = ballistic_solution_.data[0];
      ballistic_pitch_ = ballistic_solution_.data[1];
    }
    else
    {
      ballistic_yaw_ = deploy_yaw_;
      ballistic_pitch_ = deploy_pitch_;
    }
    gimbal_cmd_sender_->setGimbalTrajFrameId("base_link");
    gimbal_cmd_sender_->setMode(rm_msgs::GimbalCmd::TRAJ);
    gimbal_cmd_sender_->setGimbalTraj(ballistic_yaw_, ballistic_pitch_);
    setChassisMode(rm_msgs::ChassisCmd::DEPLOY);
    shooter_cmd_sender_->setDeployState(true);
    if (image_transmission_cmd_sender_)
      image_transmission_cmd_sender_->on();
    deployed_ = true;
  }
  else
  {
    setChassisMode(rm_msgs::ChassisCmd::FOLLOW);
    gimbal_cmd_sender_->setMode(rm_msgs::GimbalCmd::RATE);
    shooter_cmd_sender_->setDeployState(false);
    if (image_transmission_cmd_sender_)
      image_transmission_cmd_sender_->off();
    deployed_ = false;
  }
}

void ChassisGimbalShooterManual::shiftPress()
{
  if (chassis_cmd_sender_->getMsg()->mode != rm_msgs::ChassisCmd::FOLLOW && is_gyro_ && !deployed_)
  {
    setChassisMode(rm_msgs::ChassisCmd::FOLLOW);
    gimbal_cmd_sender_->setMode(rm_msgs::GimbalCmd::RATE);
  }
  chassis_cmd_sender_->power_limit_->updateState(rm_common::PowerLimit::BURST);
}

void ChassisGimbalShooterManual::shiftRelease()
{
  if (chassis_cmd_sender_->getMsg()->mode == rm_msgs::ChassisCmd::RAW ||
      std::sqrt(std::pow(vel_cmd_sender_->getMsg()->linear.x, 2) + std::pow(vel_cmd_sender_->getMsg()->linear.y, 2)) >
          0.0)
    chassis_cmd_sender_->power_limit_->updateState(rm_common::PowerLimit::NORMAL);
  else
    chassis_cmd_sender_->power_limit_->updateState(rm_common::PowerLimit::CHARGE);
}

void ChassisGimbalShooterManual::ctrlVPress()
{
  if (shooter_cmd_sender_->getShootFrequency() != rm_common::HeatLimit::LOW)
    shooter_cmd_sender_->setShootFrequency(rm_common::HeatLimit::LOW);
  else
    shooter_cmd_sender_->setShootFrequency(rm_common::HeatLimit::HIGH);
}

void ChassisGimbalShooterManual::ctrlRPress()
{
  relocate_srv_->callService();
}

void ChassisGimbalShooterManual::ctrlBPress()
{
  color_change_srv_->changeColor();
  switch_detection_srv_->switchEnemyColor();
  switch_detection_srv_->callService();
}

void ChassisGimbalShooterManual::ctrlQPress()
{
  shooter_calibration_->reset();
  gimbal_calibration_->reset();
}

void ChassisGimbalShooterManual::ctrlCPress()
{
  std::string target_frame;
  if (!is_follow_yaw_reverse_)
  {
    target_frame = "yaw_reverse";
    is_follow_yaw_reverse_ = true;
  }
  else
  {
    target_frame = "yaw";
    is_follow_yaw_reverse_ = false;
  }
  chassis_cmd_sender_->setFollowSourceFrame(target_frame);
}

void ChassisGimbalShooterManual::ctrlZPress()
{
  if (image_transmission_cmd_sender_)
    image_transmission_cmd_sender_->changePosition(scale_);
}

void ChassisGimbalShooterManual::ctrlXPress()
{
  if (image_transmission_cmd_sender_)
    image_transmission_cmd_sender_->changePosition(-scale_);
}

}  // namespace rm_manual
