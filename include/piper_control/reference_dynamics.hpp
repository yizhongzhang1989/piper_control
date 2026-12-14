#pragma once

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <piper_x_driver/gravity.hpp>

namespace piper_control {

// Rigid-body reference inertia and Coriolis/centrifugal effort. No gravity,
// friction or rotor-inertia identification is implicit in this CAD model.
class ReferenceDynamics {
public:
  using Vec = piper_x_driver::Vec6;
  using Point = piper_x_driver::Vec3;
  using Matrix = piper_x_driver::Mat3;
  using Body = piper_x_driver::RigidBody;
  struct Configuration {
    double scale{0.}, filter_time{.005}, acceleration_limit{5.};
    Vec torque_limit{}, torque_rate{}, additional_joint_inertia{};
  };

  ReferenceDynamics(const piper_x_driver::ArmChainModel & model, const Body & payload,
                    const Configuration & config) : model_(model), payload_(payload), config_(config) {
    bounded(config.scale,0.,1.); bounded(config.filter_time,.001,.05);
    bounded(config.acceleration_limit,.1,20.);
    for (size_t i=0;i<6;++i) {
      bounded(config.torque_limit[i],0.,1.);
      bounded(config.additional_joint_inertia[i],0.,.05);
      // Faster small-effort experiments retain a separate amplitude bound.
      // These configuration limits are not actuator ratings.
      bounded(config.torque_rate[i],0.,config.torque_limit[i]<=.5 ? 40. : 20.);
      if (config.torque_limit[i]>0. && config.torque_rate[i]<=0.)
        throw std::invalid_argument("Reference dynamics torque cap requires slew limit");
      validate_body({model.link_mass[i],model.link_com[i],model.link_inertia[i]});
      for (double x:model.joint_xyz[i]) bounded(x,-2.,2.);
      const auto & r=model.joint_rot[i];
      for (size_t a=0;a<3;++a) for (size_t b=0;b<3;++b) {
        double v=0.;for(size_t k=0;k<3;++k){bounded(r[k][a],-1.,1.);v+=r[k][a]*r[k][b];}
        if(std::abs(v-(a==b?1.:0.))>1e-6) throw std::invalid_argument("Reference dynamics invalid rotation");
      }
      if (dot(cross({r[0][0],r[1][0],r[2][0]},{r[0][1],r[1][1],r[2][1]}),
              {r[0][2],r[1][2],r[2][2]})<.999999)
        throw std::invalid_argument("Reference dynamics improper rotation");
    }
    validate_body(payload_); reset();
  }

  // Complete coupling, including efforts on axes with zero reference velocity.
  Vec evaluate(const Vec & q, const Vec & v, const Vec & a) const {
    for(const auto & x:{q,v,a})for(double z:x)if(!std::isfinite(z))
      throw std::invalid_argument("Nonfinite reference dynamics state");
    const auto fk=piper_x_driver::fast_fk_with_model(model_,q,payload_.com_m);
    Point previous_origin{}, omega{}, alpha{}, origin_accel{};
    Vec torque{};
    for(size_t i=0;i<6;++i) {
      const auto r=sub(fk.origins[i],previous_origin);
      origin_accel=add(origin_accel,add(cross(alpha,r),cross(omega,cross(omega,r))));
      const auto z=fk.axes[i];
      alpha=add(alpha,add(mul(z,a[i]),mul(cross(omega,z),v[i])));
      omega=add(omega,mul(z,v[i]));previous_origin=fk.origins[i];
      add_body(torque,fk,i,fk.centers[i],model_.link_mass[i],model_.link_inertia[i],
               fk.rots[i],origin_accel,omega,alpha);
    }
    add_body(torque,fk,5,fk.centers[6],payload_.mass_kg,payload_.inertia,
             fk.rots[5],origin_accel,omega,alpha);
    for(double x:torque)if(!std::isfinite(x))throw std::runtime_error("Nonfinite reference dynamics effort");
    return torque;
  }

  const Vec & advance(const Vec & q, const Vec & v, const Vec & measured, double dt) {
    for(const auto & x:{q,v,measured})for(double z:x)if(!std::isfinite(z)) {
      reset();throw std::invalid_argument("Nonfinite reference dynamics input");
    }
    if(!std::isfinite(dt)){reset();throw std::invalid_argument("Nonfinite reference dynamics period");}
    if(config_.scale==0. || dt<.0001 || dt>.02){reset();return torque_;}
    for(size_t j=0;j<6;++j)if(std::abs(q[j]-measured[j])>.03){reset();return torque_;}
    if(std::all_of(v.begin(),v.end(),[](double x){return std::abs(x)<=1e-6;})) {
      reset(); previous_velocity_=v; valid_=true; return torque_;
    }
    if(!valid_){previous_velocity_=v;valid_=true;return torque_;}
    for(size_t j=0;j<6;++j) {
      const double raw=(v[j]-previous_velocity_[j])/dt;
      const double clipped=std::clamp(raw,-config_.acceleration_limit,config_.acceleration_limit);
      acceleration_[j]+=dt/(config_.filter_time+dt)*(clipped-acceleration_[j]);
    }
    previous_velocity_=v;
    try {
      raw_effort_=evaluate(q,v,acceleration_);
      for(size_t j=0;j<6;++j)
        raw_effort_[j]+=config_.additional_joint_inertia[j]*acceleration_[j];
    }
    catch(...){reset();throw;}
    for(size_t j=0;j<6;++j) {
      const double target=std::clamp(config_.scale*raw_effort_[j],-config_.torque_limit[j],config_.torque_limit[j]);
      const double step=config_.torque_rate[j]*dt;
      torque_[j]+=std::clamp(target-torque_[j],-step,step);
    }
    active_=std::any_of(torque_.begin(),torque_.end(),[](double x){return x!=0.;});
    return torque_;
  }
  void reset(){valid_=active_=false;previous_velocity_.fill(0.);acceleration_.fill(0.);raw_effort_.fill(0.);torque_.fill(0.);}
  bool active()const{return active_;}
  const Vec & torque()const{return torque_;}
  const Vec & acceleration()const{return acceleration_;}
  const Vec & raw_effort()const{return raw_effort_;}
  const Configuration & configuration()const{return config_;}
  const Body & payload()const{return payload_;}
  const std::string & model_path()const{return model_.urdf_path;}

private:
  static void bounded(double x,double lo,double hi){if(!std::isfinite(x)||x<lo||x>hi)throw std::invalid_argument("Invalid reference dynamics bound");}
  static void validate_body(const Body & b) {
    bounded(b.mass_kg,0.,10.);for(double x:b.com_m)bounded(x,-1.,1.);
    for(size_t i=0;i<3;++i)for(size_t j=0;j<3;++j) {
      bounded(b.inertia[i][j],-2.,2.);
      if(std::abs(b.inertia[i][j]-b.inertia[j][i])>1e-12)throw std::invalid_argument("Asymmetric reference dynamics inertia");
    }
    // Positive semidefinite and physically realizable second-moment matrix:
    // S=tr(I)/2*Id-I must be positive semidefinite (principal-minor criterion).
    auto s=b.inertia;double tr=0.;for(size_t i=0;i<3;++i)tr+=s[i][i];
    for(size_t i=0;i<3;++i)for(size_t j=0;j<3;++j)s[i][j]=(i==j?.5*tr:0.)-s[i][j];
    for(size_t i=0;i<3;++i) {
      if(s[i][i]<-1e-12)throw std::invalid_argument("Invalid reference dynamics inertia");
      for(size_t j=i+1;j<3;++j)if(s[i][i]*s[j][j]-s[i][j]*s[j][i]<-1e-12)
        throw std::invalid_argument("Invalid reference dynamics inertia");
    }
    if(dot(s[0],cross(s[1],s[2]))<-1e-12)throw std::invalid_argument("Invalid reference dynamics inertia");
    if(b.mass_kg==0. && tr!=0.)throw std::invalid_argument("Massless reference dynamics body has inertia");
  }
  static Point add(Point a,const Point & b){for(size_t k=0;k<3;++k)a[k]+=b[k];return a;}
  static Point sub(Point a,const Point & b){for(size_t k=0;k<3;++k)a[k]-=b[k];return a;}
  static Point mul(Point a,double s){for(double & x:a)x*=s;return a;}
  static double dot(const Point & a,const Point & b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
  static Point cross(const Point & a,const Point & b){return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]};}
  static Point product(const Matrix & m,const Point & v){return {dot(m[0],v),dot(m[1],v),dot(m[2],v)};}
  static Point inertia_product(const Matrix & r,const Matrix & inertia,const Point & v) {
    Point local{};for(size_t i=0;i<3;++i)for(size_t j=0;j<3;++j)local[i]+=r[j][i]*v[j];
    return product(r,product(inertia,local));
  }
  static void add_body(Vec & tau,const piper_x_driver::FkResult & fk,size_t last,const Point & center,
      double mass,const Matrix & inertia,const Matrix & r,const Point & origin_accel,const Point & omega,const Point & alpha) {
    const auto arm=sub(center,fk.origins[last]);
    const auto force=mul(add(origin_accel,add(cross(alpha,arm),cross(omega,cross(omega,arm)))),mass);
    const auto moment=add(inertia_product(r,inertia,alpha),cross(omega,inertia_product(r,inertia,omega)));
    for(size_t j=0;j<=last;++j)tau[j]+=dot(fk.axes[j],add(moment,cross(sub(center,fk.origins[j]),force)));
  }
  piper_x_driver::ArmChainModel model_;
  Body payload_;
  Configuration config_;
  bool valid_{false},active_{false};
  Vec previous_velocity_{},acceleration_{},raw_effort_{},torque_{};
};
}  // namespace piper_control
