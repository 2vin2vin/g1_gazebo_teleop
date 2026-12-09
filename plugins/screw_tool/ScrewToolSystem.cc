// ScrewToolSystem: world system for the screw-and-nut mechanism and the power tool (worlds/warehouse_floor.sdf).
//
// Every physics step (1 kHz) it:
//  * enforces the screw thread: the slide joint follows the spin joint, slide = pitch * spin / (2 pi)
//    (a velocity servo on the prismatic joint), so the screw only advances by turning;
//  * drives the screw's spin joint by torque, from one of two sources:
//      - the power tool, only while it is ENGAGED: held by the robot (grasp joint present), its bit touching the
//        screw head (real physics contacts between the two collisions), the bit coaxial with the screw (lateral
//        and angular tolerances) and the motor on. The torque is that of a slipping bit,
//        clamp(gain * (w_tool - w_screw), +-max_torque), and the equal and opposite torque is applied to the tool;
//      - the manual drive (/screw/drive_vel, from screw_controller.py), only while the tool is not engaged;
//    the thread's friction (joint friction in the world file) holds the screw when nothing turns it;
//  * stops the screw at the ends of its travel (the head seated on the nut, or the tip at the nut);
//  * spins the tool's chuck joint at the motor speed;
//  * attaches / detaches the tool to the robot's palm with a fixed joint on request (/power_tool/grasp), only if the
//    palm is at the tool's grasp frame (a real grasp, not a pick-up from a distance).
//
// Topics (gz):  in   /power_tool/motor (Double, rad/s, + = clockwise seen from behind the tool = drives the screw in)
//                    /power_tool/grasp (Boolean, true = attach, false = release)
//                    /screw/drive_vel  (Double, rad/s manual drive; NaN = let go)
//               out  /power_tool/status (StringMsg, key=value pairs, 20 Hz)
//                    /power_tool/poses  (StringMsg "name:x,y,z,qw,qx,qy,qz ...": palm, tool_grasp, tool_tip,
//                                        screw_head, 20 Hz)
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/stringmsg.pb.h>
#include <gz/msgs/wrench.pb.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <sstream>
#include <string>

#include <gz/math/Pose3.hh>
#include <gz/msgs/Utility.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/ExternalWorldWrenchCmd.hh>
#include <gz/sim/components/JointAxis.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/JointVelocityCmd.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/sim/components/ParentEntity.hh>
#include <gz/transport/Node.hh>

namespace screw_tool
{
using gz::math::Pose3d;
using gz::math::Vector3d;
using gz::sim::Entity;
using gz::sim::kNullEntity;
namespace comp = gz::sim::components;

class ScrewToolSystem : public gz::sim::System,
                        public gz::sim::ISystemConfigure,
                        public gz::sim::ISystemPreUpdate
{
public:
  void Configure(const Entity &, const std::shared_ptr<const sdf::Element> &_sdf,
                 gz::sim::EntityComponentManager &, gz::sim::EventManager &) override
  {
    auto str = [&](const char *k, const std::string &d) { return _sdf->Get<std::string>(k, d).first; };
    auto num = [&](const char *k, double d) { return _sdf->Get<double>(k, d).first; };
    auto vec = [&](const char *k, const Vector3d &d) { return _sdf->Get<Vector3d>(k, d).first; };
    screwModel = str("screw_model", "screw_nut_mechanism");
    slideJointName = str("slide_joint", "screw_slide_joint");
    spinJointName = str("spin_joint", "screw_spin_joint");
    screwLinkName = str("screw_link", "screw_link");
    headCollisionName = str("head_collision", "head_collision");
    headFace = vec("head_face", Vector3d(-0.162, 0, 0));    // screw_link frame
    screwAxis = vec("screw_axis", Vector3d(1, 0, 0)).Normalized();
    toolModel = str("tool_model", "power_tool");
    toolBaseLinkName = str("tool_base_link", "tool_base_link");
    toolBodyLinkName = str("tool_body_link", "tool_barrel_link");
    chuckJointName = str("chuck_joint", "chuck_joint");
    chuckLinkName = str("chuck_link", "tool_chuck_link");
    bitCollisionName = str("bit_collision", "bit_collision");
    tipOffset = vec("tip_offset", Vector3d(0.09, 0, 0));    // chuck link frame
    toolAxis = vec("tool_axis", Vector3d(1, 0, 0)).Normalized();
    graspFrame = Pose3d(vec("grasp_frame", Vector3d(0, 0, 0.09)), gz::math::Quaterniond::Identity);  // base link
    robotPrefix = str("robot_model", "g1");
    palmLinkName = str("palm_link", "right_hand_palm_link");
    // URDF -> SDF merges right_hand_palm_link (fixed joint) into right_wrist_yaw_link: if the palm is not a link
    // of its own, use its parent link and the palm's fixed offset in it (right_hand_palm_joint of the URDF)
    palmParentName = str("palm_parent_link", "right_wrist_yaw_link");
    palmOffset = Pose3d(vec("palm_offset", Vector3d(0.0415, -0.003, 0)), gz::math::Quaterniond::Identity);
    palmToGrasp = vec("palm_to_grasp", Vector3d(0.11, 0.045, 0));  // palm frame
    graspMaxDist = num("grasp_max_dist", 0.05);
    requireGrasp = _sdf->Get<bool>("require_grasp", true).first;  // false only for test rigs
    pitch = num("pitch", 0.01);
    lateralTol = num("lateral_tolerance", 0.006);
    angleTol = num("angle_tolerance_deg", 6.0) * GZ_PI / 180.0;
    axialTol = num("axial_tolerance", 0.006);
    contactHold = num("contact_debounce", 0.05);
    engageDelay = num("engage_delay", 0.1);
    driveGain = num("drive_gain", 0.05);
    maxTorque = num("max_torque", 1.5);
    manualGain = num("manual_gain", 0.05);
    manualMaxTorque = num("manual_max_torque", 1.5);
    slideGain = num("slide_gain", 50.0);
    threadStiffness = num("thread_stiffness", 20.0);  // N m / rad: holds the spin to the slide (no back-driving)
    threadDamping = num("thread_damping", 0.05);
    slideLower = num("slide_lower", -0.10);
    slideUpper = num("slide_upper", 0.12);

    node.Subscribe("/power_tool/motor", &ScrewToolSystem::OnMotor, this);
    node.Subscribe("/power_tool/grasp", &ScrewToolSystem::OnGrasp, this);
    node.Subscribe("/screw/drive_vel", &ScrewToolSystem::OnDrive, this);
    statusPub = node.Advertise<gz::msgs::StringMsg>("/power_tool/status");
    posesPub = node.Advertise<gz::msgs::StringMsg>("/power_tool/poses");
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &_ecm) override
  {
    if (_info.paused)
      return;
    const double dt = std::chrono::duration<double>(_info.dt).count();
    const double now = std::chrono::duration<double>(_info.simTime).count();
    if (!Resolve(_ecm))
      return;
    double motorCmd, driveCmd, driveStamp;
    int graspReq;
    {
      std::lock_guard<std::mutex> lk(mtx);
      motorCmd = motor;
      driveCmd = drive;
      driveStamp = driveTime;
      graspReq = graspRequest;
      graspRequest = -1;
      if (std::isnan(driveTime))
        driveTime = driveStamp = now;  // first message: stamp in sim time
    }

    // ---- poses
    const Pose3d screwPose = gz::sim::worldPose(screwLink, _ecm);
    const Vector3d face = screwPose.CoordPositionAdd(headFace);
    const Vector3d sAxis = screwPose.Rot().RotateVector(screwAxis);
    Pose3d chuckPose, tipPose, toolGrasp, palmPose;
    Vector3d tip, tAxis;
    if (toolOk)
    {
      chuckPose = gz::sim::worldPose(chuckLink, _ecm);
      tip = chuckPose.CoordPositionAdd(tipOffset);
      tAxis = chuckPose.Rot().RotateVector(toolAxis);
      // orientation of the tool body, not of the chuck: the chuck spins with the motor (the tip itself is on the
      // spin axis, so its position is the same either way)
      tipPose = Pose3d(tip, gz::sim::worldPose(toolBodyLink, _ecm).Rot());
      const Pose3d base = gz::sim::worldPose(toolBaseLink, _ecm);
      toolGrasp = Pose3d(base.CoordPositionAdd(graspFrame.Pos()), base.Rot());
    }
    if (palmLink != kNullEntity)
      palmPose = gz::sim::worldPose(palmLink, _ecm) * palmLinkToPalm;

    // ---- grasp joint
    if (graspReq == 1 && attachEntity == kNullEntity && toolOk && palmLink != kNullEntity)
    {
      const Vector3d palmGrasp = palmPose.CoordPositionAdd(palmToGrasp);
      const double d = palmGrasp.Distance(toolGrasp.Pos());
      if (d <= graspMaxDist)
      {
        attachEntity = _ecm.CreateEntity();
        _ecm.CreateComponent(attachEntity, comp::DetachableJoint({palmLink, toolBaseLink, "fixed"}));
        attachedTo = palmLink;
        lastEvent = "attached";
      }
      else
      {
        std::ostringstream e;
        e.precision(3);
        e << "grasp_refused_palm_" << d << "m_from_grasp_frame";
        lastEvent = e.str();
      }
    }
    else if (graspReq == 0 && attachEntity != kNullEntity)
    {
      _ecm.RequestRemoveEntity(attachEntity);
      attachEntity = kNullEntity;
      lastEvent = "released";
    }
    if (attachEntity != kNullEntity && attachedTo != palmLink)
    {  // the robot it held the tool with is gone (respawned): drop the joint
      _ecm.RequestRemoveEntity(attachEntity);
      attachEntity = kNullEntity;
      lastEvent = "released_robot_gone";
    }
    const bool attached = attachEntity != kNullEntity;

    // ---- contact between the bit and the screw head (physics contacts)
    bool touching = false;
    if (toolOk)
    {
      auto *cs = _ecm.Component<comp::ContactSensorData>(bitCollision);
      if (cs)
        for (const auto &c : cs->Data().contact())
          if ((Entity)c.collision1().id() == headCollision || (Entity)c.collision2().id() == headCollision)
          {
            touching = true;
            break;
          }
    }
    if (touching)
      lastContact = now;
    const bool contact = toolOk && now - lastContact <= contactHold;

    // ---- alignment of the bit with the screw axis
    double lateral = 1e9, angle = GZ_PI, axial = 1e9;
    if (toolOk)
    {
      angle = std::acos(std::clamp(tAxis.Dot(sAxis), -1.0, 1.0));
      const Vector3d d = tip - face;
      axial = -d.Dot(sAxis);                           // > 0: tip short of the face
      lateral = (d - sAxis * d.Dot(sAxis)).Length();   // distance from the screw axis
    }
    const bool aligned = lateral <= lateralTol && angle <= angleTol && std::abs(axial) <= axialTol;
    const bool motorOn = std::abs(motorCmd) > 1e-6;
    const bool ready = (attached || !requireGrasp) && contact && aligned;
    if (ready && motorOn)
    {
      if (std::isnan(readySince))
        readySince = now;
    }
    else
      readySince = std::numeric_limits<double>::quiet_NaN();
    const bool engaged = !std::isnan(readySince) && now - readySince >= engageDelay;

    // ---- screw state
    const double s = JointValue<comp::JointPosition>(_ecm, slideJoint);
    const double th = JointValue<comp::JointPosition>(_ecm, spinJoint);
    const double w = JointValue<comp::JointVelocity>(_ecm, spinJoint);
    const double sv = JointValue<comp::JointVelocity>(_ecm, slideJoint);
    if (std::isnan(thetaZero))
      thetaZero = th - s * 2 * GZ_PI / pitch;  // the thread phase at start

    // ---- torque on the screw
    double tauTool = 0, tauManual = 0;
    if (engaged)
      tauTool = std::clamp(driveGain * (motorCmd - w), -maxTorque, maxTorque);
    const bool manual = !engaged && !std::isnan(driveCmd) && now - driveStamp < 0.5;
    if (manual)
      tauManual = std::clamp(manualGain * (driveCmd - w), -manualMaxTorque, manualMaxTorque);
    // the thread works both ways: if the screw cannot advance (its head pushed against something), it cannot turn
    const double thOfS = thetaZero + s * 2 * GZ_PI / pitch, wOfS = sv * 2 * GZ_PI / pitch;
    const double tauThread = -threadStiffness * (th - thOfS) - threadDamping * (w - wOfS);
    double tau = tauTool + tauManual + tauThread;
    const bool atIn = s >= slideUpper - 2e-4, atOut = s <= slideLower + 2e-4;
    const double tauDrive = tauTool + tauManual;
    // blocked only while something pushes it further into the end; a drive the other way frees it at once
    const bool blocked = (atIn && (tauDrive > 0 || (tauDrive == 0 && w > 1e-3))) ||
                         (atOut && (tauDrive < 0 || (tauDrive == 0 && w < -1e-3)));
    if (blocked)
    {  // seated: the screw cannot turn further that way
      SetCmd<comp::JointVelocityCmd>(_ecm, spinJoint, 0.0);
      tau = 0;
      tauTool = 0;
    }
    else if (_ecm.Component<comp::JointVelocityCmd>(spinJoint))
      _ecm.RemoveComponent<comp::JointVelocityCmd>(spinJoint);
    SetCmd<comp::JointForceCmd>(_ecm, spinJoint, tau);

    // ---- the thread: slide follows spin
    const double sWant = (th - thetaZero) * pitch / (2 * GZ_PI);
    SetCmd<comp::JointVelocityCmd>(_ecm, slideJoint, w * pitch / (2 * GZ_PI) + slideGain * (sWant - s));

    // ---- the tool: chuck speed and the reaction torque on the tool body
    if (toolOk)
    {
      // the chuck (visual spin of the bit) follows the motor, or the screw while engaged, through a small clamped
      // torque: no servo constraint on the held tool, and far too weak to matter next to the drive (tauTool)
      const double chuckWant = !motorOn ? 0.0 : engaged ? w : motorCmd;
      const double chuckW = JointValue<comp::JointVelocity>(_ecm, chuckJoint);
      SetCmd<comp::JointForceCmd>(_ecm, chuckJoint, std::clamp(0.002 * (chuckWant - chuckW), -0.02, 0.02));
      auto *wr = _ecm.Component<comp::ExternalWorldWrenchCmd>(toolBodyLink);
      gz::msgs::Wrench msg;
      gz::msgs::Set(msg.mutable_torque(), -tauTool * sAxis);
      if (wr)
        wr->Data() = msg;
      else
        _ecm.CreateComponent(toolBodyLink, comp::ExternalWorldWrenchCmd(msg));
    }

    // ---- status
    if (now - lastPublish >= 0.05)
    {
      lastPublish = now;
      std::ostringstream o;
      o.setf(std::ios::fixed);
      o.precision(4);
      long gm0, gm1;
      {
        std::lock_guard<std::mutex> lk(mtx);
        gm0 = graspMsgs[0];
        gm1 = graspMsgs[1];
      }
      o << "grasp_msgs=" << gm1 << "/" << gm0 << " attached=" << attached << " contact=" << contact << " aligned=" << aligned << " engaged=" << engaged
        << " motor=" << motorCmd << " screw_w=" << w << " torque=" << tauTool << " manual_torque=" << tauManual
        << " lateral=" << lateral << " angle_deg=" << angle * 180 / GZ_PI << " axial=" << axial
        << " slide=" << s << " spin=" << th << " blocked=" << blocked << " robot=" << robotName
        << " event=" << lastEvent;
      gz::msgs::StringMsg sm;
      sm.set_data(o.str());
      statusPub.Publish(sm);
      // poses as text ("name:x,y,z,qw,qx,qy,qz" separated by spaces): bridges to std_msgs/String with names kept
      std::ostringstream ps;
      ps.setf(std::ios::fixed);
      ps.precision(5);
      auto add = [&](const std::string &n, const Pose3d &p) {
        ps << n << ":" << p.Pos().X() << "," << p.Pos().Y() << "," << p.Pos().Z() << "," << p.Rot().W() << ","
           << p.Rot().X() << "," << p.Rot().Y() << "," << p.Rot().Z() << " ";
      };
      if (palmLink != kNullEntity)
        add("palm", palmPose);
      if (toolOk)
      {
        add("tool_grasp", toolGrasp);
        add("tool_tip", tipPose);
      }
      add("screw_head", Pose3d(face, screwPose.Rot()));
      gz::msgs::StringMsg pm;
      pm.set_data(ps.str());
      posesPub.Publish(pm);
    }
  }

private:
  template <typename C>
  double JointValue(gz::sim::EntityComponentManager &_ecm, Entity _j)
  {
    auto *c = _ecm.Component<C>(_j);
    if (!c)
    {
      _ecm.CreateComponent(_j, C());
      return 0.0;
    }
    return c->Data().empty() ? 0.0 : c->Data()[0];
  }

  template <typename C>
  void SetCmd(gz::sim::EntityComponentManager &_ecm, Entity _j, double _v)
  {
    auto *c = _ecm.Component<C>(_j);
    if (c)
      c->Data() = {_v};
    else
      _ecm.CreateComponent(_j, C({_v}));
  }

  Entity CollisionOf(gz::sim::EntityComponentManager &_ecm, Entity _link, const std::string &_name)
  {
    return _ecm.EntityByComponents(comp::Collision(), comp::ParentEntity(_link), comp::Name(_name));
  }

  bool Resolve(gz::sim::EntityComponentManager &_ecm)
  {
    if (screwLink == kNullEntity)
    {
      Entity m = _ecm.EntityByComponents(comp::Model(), comp::Name(screwModel));
      if (m == kNullEntity)
        return false;
      gz::sim::Model model(m);
      slideJoint = model.JointByName(_ecm, slideJointName);
      spinJoint = model.JointByName(_ecm, spinJointName);
      screwLink = model.LinkByName(_ecm, screwLinkName);
      if (slideJoint == kNullEntity || spinJoint == kNullEntity || screwLink == kNullEntity)
      {
        screwLink = kNullEntity;
        return false;
      }
      headCollision = CollisionOf(_ecm, screwLink, headCollisionName);
    }
    if (!toolOk)
    {
      Entity m = _ecm.EntityByComponents(comp::Model(), comp::Name(toolModel));
      if (m != kNullEntity)
      {
        gz::sim::Model model(m);
        toolBaseLink = model.LinkByName(_ecm, toolBaseLinkName);
        toolBodyLink = model.LinkByName(_ecm, toolBodyLinkName);
        chuckLink = model.LinkByName(_ecm, chuckLinkName);
        chuckJoint = model.JointByName(_ecm, chuckJointName);
        bitCollision = chuckLink == kNullEntity ? kNullEntity : CollisionOf(_ecm, chuckLink, bitCollisionName);
        toolOk = toolBaseLink != kNullEntity && toolBodyLink != kNullEntity && chuckJoint != kNullEntity &&
                 bitCollision != kNullEntity;
        if (toolOk && !_ecm.Component<comp::ContactSensorData>(bitCollision))
          _ecm.CreateComponent(bitCollision, comp::ContactSensorData());  // ask physics for its contacts
      }
    }
    // the robot: the newest model named <prefix> or <prefix>_<n> (the walker respawns it under new names)
    Entity newest = kNullEntity;
    std::string newestName;
    _ecm.Each<comp::Model, comp::Name>([&](const Entity &_e, const comp::Model *, const comp::Name *_n) {
      const std::string &n = _n->Data();
      if ((n == robotPrefix || n.rfind(robotPrefix + "_", 0) == 0) && _e > newest)
      {
        newest = _e;
        newestName = n;
      }
      return true;
    });
    if (newest != robotModel || (newest != kNullEntity && palmLink == kNullEntity))
    {
      robotModel = newest;
      robotName = newestName;
      palmLink = kNullEntity;
      palmLinkToPalm = Pose3d::Zero;
      if (newest != kNullEntity)
      {
        gz::sim::Model model(newest);
        palmLink = model.LinkByName(_ecm, palmLinkName);
        if (palmLink == kNullEntity)
        {
          palmLink = model.LinkByName(_ecm, palmParentName);
          palmLinkToPalm = palmOffset;
        }
      }
    }
    return true;
  }

  void OnMotor(const gz::msgs::Double &_m)
  {
    std::lock_guard<std::mutex> lk(mtx);
    motor = _m.data();
  }
  void OnGrasp(const gz::msgs::Boolean &_m)
  {
    std::lock_guard<std::mutex> lk(mtx);
    graspRequest = _m.data() ? 1 : 0;
    ++graspMsgs[graspRequest];
  }
  void OnDrive(const gz::msgs::Double &_m)
  {
    std::lock_guard<std::mutex> lk(mtx);
    drive = _m.data();
    driveTime = std::numeric_limits<double>::quiet_NaN();  // stamped in sim time on the next step
  }

  // parameters
  std::string screwModel, slideJointName, spinJointName, screwLinkName, headCollisionName;
  std::string toolModel, toolBaseLinkName, toolBodyLinkName, chuckJointName, chuckLinkName, bitCollisionName;
  std::string robotPrefix, palmLinkName, palmParentName;
  Pose3d palmOffset, palmLinkToPalm;
  Vector3d headFace, screwAxis, tipOffset, toolAxis, palmToGrasp;
  Pose3d graspFrame;
  bool requireGrasp{true};
  double graspMaxDist{0.05}, pitch{0.01}, lateralTol{0.006}, angleTol{0.1}, axialTol{0.006}, contactHold{0.05};
  double engageDelay{0.1}, driveGain{0.05}, maxTorque{1.5}, manualGain{0.05}, manualMaxTorque{1.5};
  double slideGain{50}, slideLower{-0.1}, slideUpper{0.12}, threadStiffness{20}, threadDamping{0.05};

  // entities
  Entity slideJoint{kNullEntity}, spinJoint{kNullEntity}, screwLink{kNullEntity}, headCollision{kNullEntity};
  Entity toolBaseLink{kNullEntity}, toolBodyLink{kNullEntity}, chuckLink{kNullEntity}, chuckJoint{kNullEntity};
  Entity bitCollision{kNullEntity}, robotModel{kNullEntity}, palmLink{kNullEntity};
  Entity attachEntity{kNullEntity}, attachedTo{kNullEntity};
  bool toolOk{false};
  std::string robotName{"none"}, lastEvent{"none"};

  // state
  double thetaZero{std::numeric_limits<double>::quiet_NaN()};
  double lastContact{-1e9}, lastPublish{-1e9};
  double readySince{std::numeric_limits<double>::quiet_NaN()};

  // commands (transport thread)
  std::mutex mtx;
  double motor{0}, drive{std::numeric_limits<double>::quiet_NaN()}, driveTime{-1e9};
  int graspRequest{-1};
  long graspMsgs[2]{0, 0};  // received grasp requests: [false, true]

  gz::transport::Node node;
  gz::transport::Node::Publisher statusPub, posesPub;
};
}  // namespace screw_tool

GZ_ADD_PLUGIN(screw_tool::ScrewToolSystem, gz::sim::System, screw_tool::ScrewToolSystem::ISystemConfigure,
              screw_tool::ScrewToolSystem::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(screw_tool::ScrewToolSystem, "screw_tool::ScrewToolSystem")
