"""Independent rigid-body oracle and bounded runtime law; no hardware."""
import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET
import numpy as np
import pytest

@pytest.mark.skipif(os.environ.get('PIPER_TEST_NATIVE_HELPER')!='1',reason='Built native underlay required')
def test_reference_dynamics_matches_independent_inverse_dynamics(tmp_path):
    import pybullet as p
    from piper_control.model import RobotModel
    root=ET.fromstring(RobotModel().description)
    keep={'base_link',*[f'link{i}' for i in range(1,7)]}
    for child in list(root):
        if child.tag=='link' and child.get('name') not in keep:root.remove(child)
        elif child.tag=='joint' and child.get('name') not in [f'joint{i}' for i in range(1,7)]:root.remove(child)
    for link in root.findall('link'):
        for child in list(link):
            if child.tag in ('visual','collision'):link.remove(child)
    # Exercise nonzero inertial orientation and an independently corrected chain.
    root.find("link[@name='link3']/inertial/origin").set('rpy','.2 -.1 .3')
    root.find("joint[@name='joint2']/origin").set('xyz','.002 -.003 .004')
    payload=ET.SubElement(root,'link',name='payload');body=ET.SubElement(payload,'inertial')
    ET.SubElement(body,'origin',xyz='.01 -.02 .08',rpy='0 0 0')
    ET.SubElement(body,'mass',value='.54')
    ET.SubElement(body,'inertia',ixx='.001',ixy='.0001',ixz='-.00005',iyy='.0012',iyz='.00003',izz='.0008')
    joint=ET.SubElement(root,'joint',name='payload_joint',type='fixed')
    ET.SubElement(joint,'parent',link='link6');ET.SubElement(joint,'child',link='payload');ET.SubElement(joint,'origin',xyz='0 0 0',rpy='0 0 0')
    urdf=tmp_path/'model.urdf';urdf.write_bytes(ET.tostring(root))
    cid=p.connect(p.DIRECT)
    try:
        bid=p.loadURDF(str(urdf),useFixedBase=True,flags=p.URDF_USE_INERTIA_FROM_FILE,physicsClientId=cid)
        p.setGravity(0,0,0,physicsClientId=cid)
        rng=np.random.default_rng(837);data=[]
        for _ in range(96):
            q=rng.uniform(-1.,1.,6);v=rng.uniform(-.5,.5,6);a=rng.uniform(-14,14,6)
            expected=p.calculateInverseDynamics(bid,q.tolist(),v.tolist(),a.tolist(),physicsClientId=cid)
            data.append(np.r_[q,v,a,expected])
    finally:p.disconnect(cid)
    # Independent engines differ by a few 1e-8 Nm in inertial-frame diagonalization.
    # 1e-7 Nm remains over four orders below the finest actuator torque code.
    reference=tmp_path/'reference.txt';np.savetxt(reference,data,fmt='%.17g')
    (tmp_path/'check.cpp').write_text(r'''
#include "piper_control/reference_dynamics.hpp"
#include <cassert>
#include <fstream>
#include <limits>
using D=piper_control::ReferenceDynamics;
int main(int argc,char**argv) {
 assert(argc==3);auto model=piper_x_driver::load_arm_chain_model(argv[1]);
 D::Body body{.54,{.01,-.02,.08},{{{.001,.0001,-.00005},{.0001,.0012,.00003},{-.00005,.00003,.0008}}}};
 D::Configuration cfg;cfg.scale=.5;cfg.torque_limit.fill(.2);cfg.torque_rate.fill(2.);
 D d(model,body,cfg);std::ifstream input(argv[2]);
 for(int n=0;n<96;++n){D::Vec q{},v{},a{},expected{};for(auto*x:{&q,&v,&a,&expected})for(double&z:*x)input>>z;
   assert(input.good());auto out=d.evaluate(q,v,a);for(size_t j=0;j<6;++j)assert(std::abs(out[j]-expected[j])<1e-7);}
 D::Vec q{{.1,.9,-.9,1.2,.2,-.1}},v{},a{},prior{};
 assert(d.evaluate(q,v,a)==D::Vec{});a[3]=1.;auto coupling=d.evaluate(q,v,a);assert(std::abs(coupling[2])>1e-3);
 assert(d.advance(q,v,q,.005)==D::Vec{});
 for(int i=0;i<300;++i){v[3]=.2*std::sin(i*.1);auto out=d.advance(q,v,q,.005);
   for(size_t j=0;j<6;++j){assert(std::abs(out[j])<=.2+1e-12);assert(std::abs(out[j]-prior[j])<=.01+1e-12);}
   prior=out;}
 assert(d.active());d.reset();assert(!d.active() && d.torque()==D::Vec{} && d.acceleration()==D::Vec{});
 v[3]=.1;assert(d.advance(q,v,q,.005)==D::Vec{}); // Seed, no stale derivative.
 v[3]=.2;d.advance(q,v,q,.005);assert(d.active());
 assert(d.advance(q,v,q,.021)==D::Vec{});assert(!d.active());
 d.advance(q,v,q,.005);v[3]=.1;d.advance(q,v,q,.005);assert(d.active());
 auto far=q;far[3]+=.031;assert(d.advance(q,v,far,.005)==D::Vec{});
 d.advance(q,v,q,.005);v[3]=.2;d.advance(q,v,q,.005);assert(d.active());
 assert(d.advance(q,D::Vec{},q,.005)==D::Vec{});assert(!d.active());
 auto bad=q;bad[1]=std::numeric_limits<double>::quiet_NaN();bool threw=false;
 try{d.advance(bad,v,q,.005);}catch(...){threw=true;}assert(threw && !d.active() && d.torque()==D::Vec{});
 auto fast=cfg;fast.scale=1.;fast.filter_time=.001;fast.acceleration_limit=14.;
 fast.torque_limit.fill(.5);fast.torque_rate.fill(40.);D f(model,body,fast);
 prior.fill(0.);double largest_step=0.;
 for(int i=0;i<30;++i){v[3]=i%2 ? .07 : -.07;auto out=f.advance(q,v,q,.005);
   for(size_t j=0;j<6;++j){const auto step=std::abs(out[j]-prior[j]);largest_step=std::max(largest_step,step);
     assert(std::abs(out[j])<=.5+1e-12);assert(step<=.2+1e-12);}prior=out;}
 assert(largest_step>.1);assert(f.active());f.reset();assert(f.torque()==D::Vec{} && !f.active());
 assert(f.advance(q,v,q,.005)==D::Vec{});v[3]=-.07;f.advance(q,v,q,.005);
 assert(f.advance(q,D::Vec{},q,.005)==D::Vec{} && !f.active());
 auto masked_cfg=fast;masked_cfg.torque_limit[2]=masked_cfg.torque_rate[2]=0.;
 D unmasked(model,body,fast),masked(model,body,masked_cfg);bool saw_coupling=false;
 for(int i=0;i<30;++i){v[3]=.15*std::sin(i*.3);auto aout=unmasked.advance(q,v,q,.005);auto bout=masked.advance(q,v,q,.005);
   assert(bout[2]==0.);saw_coupling|=std::abs(aout[2])>.01;
   for(size_t j=0;j<6;++j)if(j!=2)assert(aout[j]==bout[j]);}
 assert(saw_coupling);masked.reset();assert(masked.torque()==D::Vec{} && !masked.active());
 auto extra_cfg=fast;extra_cfg.additional_joint_inertia[3]=.01;D extra(model,body,extra_cfg);
 for(int i=0;i<100;++i){v[3]=.15*std::sin(i*.3);extra.advance(q,v,q,.005);
   auto cad=extra.evaluate(q,v,extra.acceleration());
   for(size_t j=0;j<6;++j)assert(std::abs(extra.raw_effort()[j]-cad[j]-(j==3?.01*extra.acceleration()[j]:0.))<1e-12);}
 extra.reset();assert(extra.raw_effort()==D::Vec{} && extra.acceleration()==D::Vec{} && !extra.active());
 auto legacy=cfg;legacy.torque_limit.fill(1.);legacy.torque_rate.fill(20.);D legacy_boundary(model,body,legacy);
 for(int kind=0;kind<13;++kind){auto c=cfg;auto b=body;
   if(kind==0)c.scale=1.1;if(kind==1)c.filter_time=0.;if(kind==2)c.acceleration_limit=21.;
   if(kind==3)c.torque_rate[0]=0.;if(kind==4)b.mass_kg=-1.;if(kind==5)b.inertia[0][0]=-.001;
   if(kind==6)b.inertia[0][0]=1.;if(kind==7)c.torque_rate[2]=40.001;
   if(kind==8){c.torque_limit[2]=.50001;c.torque_rate[2]=20.001;}
   if(kind==9)c.torque_rate[2]=std::numeric_limits<double>::quiet_NaN();
   if(kind==10)c.additional_joint_inertia[3]=-.001;
   if(kind==11)c.additional_joint_inertia[3]=.05001;
   if(kind==12)c.additional_joint_inertia[3]=std::numeric_limits<double>::quiet_NaN();
   threw=false;try{D invalid(model,b,c);}catch(...){threw=true;}assert(threw);}
}
''')
    (tmp_path/'CMakeLists.txt').write_text('''cmake_minimum_required(VERSION 3.16)
project(reference_dynamics_check)
find_package(ament_cmake REQUIRED)
find_package(piper_x_driver REQUIRED)
add_executable(check check.cpp)
target_compile_features(check PRIVATE cxx_std_17)
target_compile_options(check PRIVATE -Wall -Wextra -Werror -Wno-misleading-indentation -UNDEBUG)
target_include_directories(check PRIVATE "${CONTROL_INCLUDE}")
ament_target_dependencies(check piper_x_driver)
''')
    include=Path(__file__).resolve().parents[1]/'include'
    subprocess.run(['cmake','-S',str(tmp_path),'-B',str(tmp_path/'build'),f'-DCONTROL_INCLUDE={include}'],check=True,capture_output=True)
    subprocess.run(['cmake','--build',str(tmp_path/'build'),'-j2'],check=True,capture_output=True)
    subprocess.run([str(tmp_path/'build/check'),str(urdf),str(reference)],check=True,cwd=tmp_path)


def test_bullet_dynamics_uses_instance_description(tmp_path):
    from piper_control.model import RobotModel
    from piper_control.backends.dynamics import BulletModel
    import pybullet as bullet
    model=RobotModel();root=ET.fromstring(model.description)
    root.find("joint[@name='joint2']/origin").set('xyz','.02 -.01 .01')
    root.find("joint[@name='joint3']/origin").set('xyz','.31 0 0')
    model.description=ET.tostring(root);model.calibration={'scope':'test corrected description'}
    # Build an independent directly loaded corrected URDF, avoiding the helper.
    for link in root.findall('link'):
        for child in list(link):
            if child.tag in ('visual','collision'):link.remove(child)
    path=tmp_path/'independent.urdf';path.write_bytes(ET.tostring(root))
    cid=bullet.connect(bullet.DIRECT)
    try:
        body=bullet.loadURDF(str(path),useFixedBase=True,flags=bullet.URDF_USE_INERTIA_FROM_FILE,physicsClientId=cid)
        bullet.setGravity(0,0,-9.81,physicsClientId=cid)
        q=[.1,.9,-.9,1.2,.2,-.1,0.,0.];v=[.1,.2,-.2,.1,.01,-.01,0.,0.];a=[.2,.5,-.3,.1,0.,0.,0.,0.]
        expected=np.array(bullet.calculateInverseDynamics(body,q,v,a,physicsClientId=cid))[:6]-np.array(bullet.calculateInverseDynamics(body,q,[0.]*8,[0.]*8,physicsClientId=cid))[:6]
        corrected=BulletModel(model);nominal=BulletModel(RobotModel())
        try:
            assert corrected.dynamic_efforts(q[:6],v[:6],a[:6])==pytest.approx(expected,abs=1e-10)
            assert np.max(abs(nominal.dynamic_efforts(q[:6],v[:6],a[:6])-expected))>.001
        finally:corrected.close();nominal.close()
    finally:bullet.disconnect(cid)
