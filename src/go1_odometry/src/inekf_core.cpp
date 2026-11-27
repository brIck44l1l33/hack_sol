// SPDX-License-Identifier: GPL-3.0-or-later
#include "go1_odometry/inekf_core.hpp"
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>

namespace go1_odom {
void DorabConfig::validate() const {
  for(double x:{gyro_noise,accel_noise,gyro_bias_noise,accel_bias_noise,contact_noise,orientation_sigma,
      foot_sigma,max_tilt,min_height,max_height,history,max_imu_extrapolation,lidar_gate,contact_gate,
      slip_speed,slip_hold,flat_ground_sigma,unknown_accel_noise,support_height_sigma,height_gate})
    if(!std::isfinite(x)||x<=0)throw std::runtime_error("nonpositive or nonfinite InEKF parameter");
  if(max_tilt>=1.5707963267948966||max_height<=min_height||history>3.||max_imu_extrapolation>.2)
    throw std::runtime_error("invalid InEKF geometry/history bounds");
}
DorabCore::DorabCore(const DorabConfig& cfg):cfg_(cfg),filter_(std::make_unique<inekf::InEKF>()) {
  cfg_.validate();inekf::NoiseParams noise;
  noise.setGyroscopeNoise(cfg.gyro_noise);noise.setAccelerometerNoise(cfg.accel_noise);
  noise.setGyroscopeBiasNoise(cfg.gyro_bias_noise);noise.setAccelerometerBiasNoise(cfg.accel_bias_noise);
  noise.setContactNoise(cfg.contact_noise);filter_->setNoiseParams(noise);
}
DorabCore::DorabCore(const DorabCore& other):DorabCore(other.cfg_){*this=other;}
DorabCore& DorabCore::operator=(const DorabCore& o){
  if(this==&o)return *this;
  cfg_=o.cfg_;filter_=std::make_unique<inekf::InEKF>(*o.filter_);
  time_=o.time_;last_imu_=o.last_imu_;last_lidar_=o.last_lidar_;last_lidar_seen_=o.last_lidar_seen_;ground_center_z_=o.ground_center_z_;
  last_feet_time_=o.last_feet_time_;initialized_=o.initialized_;have_ground_=o.have_ground_;have_feet_=o.have_feet_;
  omega_=o.omega_;specific_force_=o.specific_force_;linear_acceleration_=o.linear_acceleration_;
  measured_orientation_=o.measured_orientation_;previous_feet_orientation_=o.previous_feet_orientation_;
  previous_feet_=o.previous_feet_;slip_until_=o.slip_until_;lidar_world_=o.lidar_world_;
  previous_lidar_world_=o.previous_lidar_world_;lidar_consistency_=o.lidar_consistency_;
  rejected_contacts=o.rejected_contacts;rejected_lidar=o.rejected_lidar;lidar_recoveries=o.lidar_recoveries;
  last_height_=o.last_height_;last_height_correction_=o.last_height_correction_;height_offset_=o.height_offset_;
  previous_height_=o.previous_height_;height_reference_=o.height_reference_;height_consistency_=o.height_consistency_;
  height_updates=o.height_updates;height_rejected=o.height_rejected;height_recoveries=o.height_recoveries;
  height_redundant=o.height_redundant;
  return *this;
}
bool DorabCore::correct(const Eigen::VectorXd& residual,const Eigen::MatrixXd& H,const Eigen::MatrixXd& N,double gate){
  auto state=filter_->getState();Eigen::MatrixXd P=state.getP(),S=H*P*H.transpose()+N;
  if(!residual.allFinite()||!S.allFinite())return false;
  Eigen::LDLT<Eigen::MatrixXd> solver(S);
  if(solver.info()!=Eigen::Success||solver.vectorD().minCoeff()<=0)return false;
  double nis=residual.dot(solver.solve(residual));
  if(!std::isfinite(nis)||(gate>0&&nis>gate*gate))return false;
  Eigen::VectorXd Y=Eigen::VectorXd::Zero(state.dimX()),b=Y;
  Eigen::MatrixXd PI=Eigen::MatrixXd::Zero(residual.size(),state.dimX());
  // General residual, using the library's invariant group update and Joseph P.
  b.head(residual.size())=-residual;PI.leftCols(residual.size()).setIdentity();
  Eigen::MatrixXd h=H,n=N;inekf::Observation observation(Y,b,h,n,PI);filter_->Correct(observation);
  return true;
}
void DorabCore::orientationCorrection(const Q& orientation){
  auto state=filter_->getState();Q difference(orientation.normalized().toRotationMatrix()*state.getRotation().transpose());
  Eigen::AngleAxisd angle(difference.normalized());V3 residual=angle.axis()*angle.angle();
  Eigen::MatrixXd H=Eigen::MatrixXd::Zero(3,state.dimP());H.leftCols(3).setIdentity();
  // Validated simulator orientation is an absolute attitude observation. Do not
  // reject real falls merely because the angle exceeds a planar-motion gate.
  correct(residual,H,Eigen::Matrix3d::Identity()*cfg_.orientation_sigma*cfg_.orientation_sigma,0.);
}
void DorabCore::advance(double target){
  if(!initialized_)return;
  if(!std::isfinite(target)||target<time_-1e-8)throw std::runtime_error("InEKF time moved backwards");
  if(have_feet_&&target-last_feet_time_>.1){removeContacts();have_feet_=false;}
  double observed_end=std::min(target,last_imu_+cfg_.max_imu_extrapolation);
  while(time_<observed_end-1e-10){
    double dt=std::min(.01,observed_end-time_);Eigen::Matrix<double,6,1> input;
    input<<omega_,specific_force_;filter_->Propagate(input,dt);time_+=dt;
  }
  if(target>time_+1e-10){
    // Acceleration is unavailable: a noisy coasting model, not repeated old IMU.
    double dt=target-time_;auto state=filter_->getState();state.setPosition(state.getPosition()+state.getVelocity()*dt);
    Eigen::MatrixXd F=Eigen::MatrixXd::Identity(state.dimP(),state.dimP());F.block<3,3>(6,3)=dt*Eigen::Matrix3d::Identity();
    Eigen::MatrixXd P=F*state.getP()*F.transpose();double q=cfg_.unknown_accel_noise*cfg_.unknown_accel_noise;
    P.block<3,3>(3,3)+=q*dt*Eigen::Matrix3d::Identity();
    P.block<3,3>(6,6)+=q*dt*dt*dt/3*Eigen::Matrix3d::Identity();
    P.block<3,3>(6,3)+=q*dt*dt/2*Eigen::Matrix3d::Identity();
    P.block<3,3>(3,6)+=q*dt*dt/2*Eigen::Matrix3d::Identity();
    P.block<3,3>(0,0)+=.1*dt*Eigen::Matrix3d::Identity();state.setP(P);filter_->setState(state);time_=target;
  }
}
void DorabCore::removeContacts(){
  std::vector<std::pair<int,bool>> contacts;inekf::vectorKinematics kinematics;
  for(int i=0;i<4;++i){contacts.emplace_back(i,false);kinematics.emplace_back(i,Eigen::Matrix4d::Identity(),Eigen::Matrix<double,6,6>::Identity());}
  filter_->setContacts(contacts);filter_->CorrectKinematics(kinematics);
}
void DorabCore::kinematics(const DorabEvent& e){
  const Eigen::Matrix3d R=e.orientation.normalized().toRotationMatrix();auto state=filter_->getState();
  bool upright=R(2,2)>=std::cos(cfg_.max_tilt);
  std::vector<std::pair<int,bool>> contacts;inekf::vectorKinematics measurements;
  auto anchors=filter_->getEstimatedContactPositions();auto X=state.getX();auto P=state.getP();
  std::vector<double> ground_candidates;
  for(int i=0;i<4;++i){
    const auto& foot=e.feet[i];double h=-(R*foot.position).z();
    bool valid=upright&&foot.position.allFinite()&&std::isfinite(foot.confidence)&&foot.confidence>.03&&
      h>=cfg_.min_height&&h<=cfg_.max_height&&e.time>=slip_until_[i];
    double sigma=cfg_.foot_sigma/std::sqrt(std::clamp(foot.confidence,.03,1.));
    if(valid&&have_feet_&&previous_feet_[i].confidence>.03&&e.time-last_feet_time_>=.005&&
       e.time-last_feet_time_<=.08&&last_lidar_>=0&&e.time-last_lidar_<=.12){
      V3 foot_velocity=(previous_feet_orientation_*previous_feet_[i].position-R*foot.position)/(e.time-last_feet_time_);
      // Compare in odom, including the same orientation interval as the foot.
      double allowance=cfg_.slip_speed+2.*std::max(0.,e.time-last_lidar_);
      if((foot_velocity.head<2>()-lidar_world_.head<2>()).norm()>allowance){
        valid=false;slip_until_[i]=e.time+cfg_.slip_hold;++rejected_contacts;
      }
    }
    auto anchor=anchors.find(i);
    if(valid&&anchor!=anchors.end()){
      Eigen::MatrixXd H=Eigen::MatrixXd::Zero(3,state.dimP());H.block<3,3>(0,6)=-Eigen::Matrix3d::Identity();
      H.block<3,3>(0,3*anchor->second-6).setIdentity();
      V3 residual=state.getRotation()*foot.position+state.getPosition()-X.block<3,1>(0,anchor->second);
      Eigen::Matrix3d S=H*P*H.transpose()+sigma*sigma*Eigen::Matrix3d::Identity();Eigen::LDLT<Eigen::Matrix3d> solver(S);
      if(solver.info()!=Eigen::Success||solver.vectorD().minCoeff()<=0||
         residual.dot(solver.solve(residual))>cfg_.contact_gate*cfg_.contact_gate){
        valid=false;slip_until_[i]=e.time+cfg_.slip_hold;++rejected_contacts;
      }
    }
    contacts.emplace_back(i,valid);Eigen::Matrix4d pose=Eigen::Matrix4d::Identity();pose.block<3,1>(0,3)=foot.position;
    Eigen::Matrix<double,6,6> covariance=Eigen::Matrix<double,6,6>::Identity();covariance.bottomRightCorner<3,3>()=sigma*sigma*Eigen::Matrix3d::Identity();
    measurements.emplace_back(i,pose,covariance);
    if(valid)ground_candidates.push_back((state.getPosition()+R*foot.position).z());
  }
  filter_->setContacts(contacts);filter_->CorrectKinematics(measurements);
  if(cfg_.flat_ground&&!have_ground_&&ground_candidates.size()>=2){
    auto bounds=std::minmax_element(ground_candidates.begin(),ground_candidates.end());
    if(*bounds.second-*bounds.first<.04){ground_center_z_=median(ground_candidates);have_ground_=true;}
  }
  if(cfg_.flat_ground&&have_ground_)floorCorrection();
  previous_feet_=e.feet;previous_feet_orientation_=e.orientation;last_feet_time_=e.time;have_feet_=true;
}
void DorabCore::floorCorrection(){
  auto anchors=filter_->getEstimatedContactPositions();
  for(const auto& item:anchors){
    auto state=filter_->getState();V3 d=state.getX().block<3,1>(0,item.second);
    Eigen::MatrixXd H=Eigen::MatrixXd::Zero(1,state.dimP());H.block<1,3>(0,0)=-inekf::skew(d).row(2);
    H(0,3*item.second-6+2)=1.;Eigen::VectorXd residual(1);residual[0]=ground_center_z_-d.z();
    Eigen::Matrix<double,1,1> N;N[0]=cfg_.flat_ground_sigma*cfg_.flat_ground_sigma;
    correct(residual,H,N,0.);
  }
}
void DorabCore::supportHeight(const DorabEvent& e){
  // This topic is a supported-foot kinematic height, not GT and not a zero-z prior.
  // Its own origin is the first supported pose. Preserve the filter's odom gauge
  // when that first measurement arrives (e.g. after a real initial drop).
  if(!cfg_.flat_ground||!cfg_.use_support_height)return;
  auto state=filter_->getState();
  if(!height_reference_){height_offset_=state.getPosition().z()-e.height;height_reference_=true;}
  bool consistent=last_height_>=0&&e.time>last_height_&&e.time-last_height_<.15&&
    std::abs(e.height-previous_height_)<.03+(e.time-last_height_);
  height_consistency_=consistent?height_consistency_+1:1;
  previous_height_=e.height;last_height_=e.time;
  // The same feet already constrain z through their grounded anchor states.
  // Avoid counting correlated kinematics twice when those constraints are active.
  if(have_ground_&&supports()>=2&&e.time-last_feet_time_<=.1){++height_redundant;return;}
  Eigen::MatrixXd H=Eigen::MatrixXd::Zero(1,state.dimP());
  H.block<1,3>(0,0)=-inekf::skew(state.getPosition()).row(2);H(0,8)=1.;
  Eigen::VectorXd residual(1);residual[0]=e.height+height_offset_-state.getPosition().z();
  Eigen::Matrix<double,1,1> N;N(0,0)=std::max(e.height_variance,cfg_.support_height_sigma*cfg_.support_height_sigma);
  bool accepted=correct(residual,H,N,cfg_.height_gate);
  if(!accepted){
    ++height_rejected;
    if(height_consistency_>=3){
      // Recover from an overconfident inertial/coasting z only after consistent
      // supported observations. A single height spike cannot reset the state.
      auto P=state.getP();P(8,8)+=std::max(.25,residual[0]*residual[0]);P(5,5)+=.25;
      state.setP(P);filter_->setState(state);
      accepted=correct(residual,H,N,cfg_.height_gate);
      if(accepted)++height_recoveries;
    }
  }
  if(accepted){last_height_correction_=e.time;++height_updates;}
}
std::string DorabCore::verticalSource() const {
  if(!initialized_)return "uninitialized";
  if(cfg_.flat_ground&&have_ground_&&supports()>=2&&time_-last_feet_time_<=.1)return "contact_plane";
  if(cfg_.flat_ground&&cfg_.use_support_height&&heightCorrectionAge()<=.15)return "supported_height";
  return "inertial_only";
}
V3 DorabCore::worldAcceleration() const {
  auto state=filter_->getState();return state.getRotation()*(specific_force_-state.getAccelerometerBias())+V3(0,0,-9.81);
}
double DorabCore::verticalVelocity() const{return filter_->getState().getVelocity().z();}
void DorabCore::lidar(const DorabEvent& e){
  auto state=filter_->getState();Eigen::Matrix3d R=state.getRotation();
  Eigen::MatrixXd H=Eigen::MatrixXd::Zero(2,state.dimP());H.block<2,3>(0,3)=R.transpose().topRows<2>();
  Eigen::Vector2d residual=e.velocity-(R.transpose()*state.getVelocity()).head<2>();
  V3 measured_world=R*V3(e.velocity.x(),e.velocity.y(),0);
  bool consistent=last_lidar_seen_>=0&&e.time-last_lidar_seen_<.16&&
    (measured_world.head<2>()-previous_lidar_world_.head<2>()).norm()<.1;
  lidar_consistency_=consistent?lidar_consistency_+1:1;
  bool accepted=correct(residual,H,e.velocity_covariance,cfg_.lidar_gate);
  if(!accepted){
    ++rejected_lidar;
    if(lidar_consistency_>=3){
      // Repeated consistent lidar can recover from an overconfident wrong
      // contact model. Inflate uncertainty and release anchors; never set v=0.
      removeContacts();state=filter_->getState();auto P=state.getP();
      P.block<3,3>(3,3)+=.25*Eigen::Matrix3d::Identity();state.setP(P);filter_->setState(state);
      H=Eigen::MatrixXd::Zero(2,state.dimP());H.block<2,3>(0,3)=state.getRotation().transpose().topRows<2>();
      residual=e.velocity-(state.getRotation().transpose()*state.getVelocity()).head<2>();
      accepted=correct(residual,H,e.velocity_covariance,cfg_.lidar_gate);
      if(accepted)++lidar_recoveries;
    }
  }
  last_lidar_seen_=e.time;previous_lidar_world_=measured_world; // Track consistency even for rejected scans.
  // A rejected scan must not masquerade as a fresh velocity observation.
  if(accepted){last_lidar_=e.time;lidar_world_=measured_world;}
}
void DorabCore::finiteState() const {
  auto state=filter_->getState();auto P=state.getP();auto R=state.getRotation();
  if(!state.getX().allFinite()||!state.getTheta().allFinite()||!P.allFinite()||
     !(R.transpose()*R).isApprox(Eigen::Matrix3d::Identity(),1e-6)||std::abs(R.determinant()-1)>1e-6||P.diagonal().minCoeff()<-1e-8)
    throw std::runtime_error("InEKF produced an invalid state or covariance");
}
void DorabCore::apply(const DorabEvent& e){
  if(!std::isfinite(e.time)||e.time<0)throw std::runtime_error("invalid InEKF event time");
  if(e.kind==DorabEventKind::Height&&(!std::isfinite(e.height)||std::abs(e.height)>1.||
      !std::isfinite(e.height_variance)||e.height_variance<=0||e.height_variance>.04))
    throw std::runtime_error("invalid supported height/covariance");
  if(e.kind==DorabEventKind::Imu){
    if(!validQuaternion(e.orientation)||!e.omega.allFinite()||!e.acceleration.allFinite()||
       !std::isfinite(e.acceleration_variance)||e.acceleration_variance<0)throw std::runtime_error("invalid InEKF IMU event");
    if(!initialized_){
      inekf::RobotState state;state.setRotation(e.orientation.normalized().toRotationMatrix());
      Eigen::MatrixXd P=Eigen::MatrixXd::Identity(15,15);
      P.block<3,3>(0,0)*=.02*.02;P.block<3,3>(3,3)*=.2*.2;P.block<3,3>(6,6)*=.01*.01;
      P.block<3,3>(9,9)*=.03*.03;P.block<3,3>(12,12)*=.15*.15;state.setP(P);filter_->setState(state);
      initialized_=true;time_=e.time;
    }else advance(e.time);
    orientationCorrection(e.orientation);measured_orientation_=e.orientation.normalized();
    omega_=e.omega;linear_acceleration_=e.acceleration;
    // The diagnostic channel is gravity-free at the trunk origin. Restore
    // specific force with the MEASURED attitude, because upstream Propagate
    // subtracts its own gravity. No low-pass delay or second gravity removal.
    specific_force_=e.acceleration+measured_orientation_.conjugate()*V3(0,0,9.81);
    double sample_period=last_imu_>=0?std::clamp(e.time-last_imu_,.0001,.1):.005;
    last_imu_=e.time;
    auto noise=filter_->getNoiseParams();double density=std::max(cfg_.accel_noise*cfg_.accel_noise,e.acceleration_variance*sample_period);
    noise.setAccelerometerNoise(std::sqrt(density));filter_->setNoiseParams(noise);
  }else if(initialized_){
    advance(e.time);
    if(e.kind==DorabEventKind::Kinematics){
      if(!validQuaternion(e.orientation))throw std::runtime_error("invalid kinematic attitude");
      for(const auto& foot:e.feet)if(!foot.position.allFinite()||!std::isfinite(foot.confidence)||foot.confidence<0||foot.confidence>1)
        throw std::runtime_error("invalid contact observation");
      kinematics(e);
    }else if(e.kind==DorabEventKind::Height){
      supportHeight(e);
    }else{
      if(!e.velocity.allFinite()||!e.velocity_covariance.allFinite()||
         !e.velocity_covariance.isApprox(e.velocity_covariance.transpose(),1e-8)||
         Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d>(e.velocity_covariance).eigenvalues().minCoeff()<=0)
        throw std::runtime_error("invalid lidar velocity/covariance");
      lidar(e);
    }
  }
  if(initialized_)finiteState();
}
int DorabCore::supports() const{return static_cast<int>(filter_->getEstimatedContactPositions().size());}
V3 DorabCore::gyroBias() const{return filter_->getState().getGyroscopeBias();}
V3 DorabCore::accelBias() const{return filter_->getState().getAccelerometerBias();}
DorabOutput DorabCore::output() const {
  if(!initialized_)throw std::runtime_error("InEKF not initialized");
  auto state=filter_->getState();auto P=state.getP();auto R=state.getRotation();DorabOutput out;
  out.time=time_;out.orientation=Q(R).normalized();out.position=state.getPosition();out.velocity_body=R.transpose()*state.getVelocity();
  out.omega_body=omega_-state.getGyroscopeBias();int n=state.dimP();
  Eigen::MatrixXd J=Eigen::MatrixXd::Zero(6,n);J.block<3,3>(0,0)=-inekf::skew(out.position);
  J.block<3,3>(0,6).setIdentity();J.block<3,3>(3,0).setIdentity();out.pose_covariance=J*P*J.transpose();
  J.setZero();J.block<3,3>(0,3)=R.transpose();J.block<3,3>(3,n-6)=-Eigen::Matrix3d::Identity();
  out.twist_covariance=J*P*J.transpose();out.twist_covariance.bottomRightCorner<3,3>()+=cfg_.gyro_noise*cfg_.gyro_noise*Eigen::Matrix3d::Identity();
  out.pose_covariance=(out.pose_covariance+out.pose_covariance.transpose()).eval()*.5;
  out.twist_covariance=(out.twist_covariance+out.twist_covariance.transpose()).eval()*.5;
  return out;
}
bool DorabTimeline::insert(const DorabEvent& e){
  if(!std::isfinite(e.time)||e.time<0)throw std::runtime_error("invalid event timestamp");
  if(base_.initialized()&&e.time<=base_.time()+1e-8){++too_old;return false;}
  auto less=[](const DorabEvent& a,const DorabEvent& b){return a.time==b.time?int(a.kind)<int(b.kind):a.time<b.time;};
  auto it=std::lower_bound(events_.begin(),events_.end(),e,less);size_t i=it-events_.begin();
  if(it!=events_.end()&&it->time==e.time&&it->kind==e.kind){++duplicates;return false;}
  DorabCore value=i?*snapshots_[i-1]:base_;
  std::vector<std::shared_ptr<const DorabCore>> replayed;replayed.reserve(events_.size()-i+1);
  value.apply(e);replayed.push_back(std::make_shared<DorabCore>(value));
  for(size_t j=i;j<events_.size();++j){value.apply(events_[j]);replayed.push_back(std::make_shared<DorabCore>(value));}
  // Commit only after a complete successful replay. A malformed event cannot
  // corrupt the retained history or make every subsequent event fail.
  if(i<events_.size())++delayed;
  events_.insert(it,e);snapshots_.erase(snapshots_.begin()+i,snapshots_.end());
  snapshots_.insert(snapshots_.end(),replayed.begin(),replayed.end());current_=value;
  while(!events_.empty()&&(events_.front().time<current_.time()-cfg_.history||events_.size()>2048)){
    base_=*snapshots_.front();events_.erase(events_.begin());snapshots_.erase(snapshots_.begin());
  }
  return true;
}
DorabCore DorabTimeline::predicted(double target) const {
  if(!std::isfinite(target))throw std::runtime_error("invalid prediction timestamp");
  if(target>=current_.time()){DorabCore out(current_);if(out.initialized())out.advance(target);return out;}
  auto it=std::upper_bound(events_.begin(),events_.end(),target,[](double t,const DorabEvent& event){return t<event.time;});
  DorabCore out=it==events_.begin()?base_:*snapshots_[size_t(it-events_.begin()-1)];
  if(out.initialized())out.advance(target);
  return out;
}
} // namespace go1_odom
