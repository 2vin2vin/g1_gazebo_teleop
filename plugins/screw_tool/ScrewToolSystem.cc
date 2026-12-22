// ScrewToolSystem: world system for the bolted flange joint and the power tool (worlds/warehouse_floor.sdf).
//
// The bolts: every <bolt> of the plugin's SDF (id, name, initial_slide) is a pair of joints <name>_slide_joint
// (prismatic) and <name>_spin_joint (revolute) with the bolt link <name>_link, in the model <bolt_model>. The id is
// the number of the ArUco marker beside the bolt (the robot finds bolts by their markers; this plugin only uses it
// to label its reports).
//
// Every physics step (1 kHz) it:
//  * enforces each bolt's thread: the slide joint follows the spin joint, slide = pitch * spin / (2 pi)
//    (a velocity servo on the prismatic joint), so a bolt only advances by turning; at start it puts every bolt at
//    its initial_slide (0 = tight, - = loosened);
//  * runs the power tool's motor as a DC motor: torque = clamp(gain * (w_cmd - w_chuck), +-max) on the chuck
//    joint (a torque-speed line: stall torque gain * w_cmd). The tool's hex socket turns a bolt's hex head through
//    physics contacts alone: this plugin applies no torque between the tool and the bolt, and the reaction
//    torque reaches the tool body (and the hand holding it) through the chuck joint;
//  * reports the socket's state for the bolt the socket is on (or nearest to, across its axis): contact (physics
//    contacts between any socket* collision of the chuck and any head_collision* of a bolt), seated / engaged
//    (held, coaxial, the head inside the socket) and the hex phase (the socket's rotation relative to the head
//    modulo 60 deg: 0 = the hexagons line up and the socket slides on);
//  * drives one bolt by torque from the manual drive (/screw/drive_vel, the bolt chosen on /screw/drive_bolt, from
//    screw_controller.py), only while the socket is not on that bolt; the thread's friction (joint friction in
//    the world file) holds a bolt when nothing turns it;
//  * stops a bolt at the ends of its travel (the head seated on the flange = tight, or fully loosened): the spin
//    joint is held, and a socket still driving it that way stalls its motor;
//  * attaches / detaches the tool to the robot's palm with a fixed joint on request (/power_tool/grasp), only if the
//    palm is at the tool's grasp frame (a real grasp, not a pick-up from a distance).
//
// Topics (gz):  in   /power_tool/motor (Double, rad/s, + = clockwise seen from behind the tool = tightens)
//                    /power_tool/grasp (Boolean, true = attach, false = release)
//                    /screw/drive_vel  (Double, rad/s manual drive; NaN = let go)
//                    /screw/drive_bolt (Int32, the id of the bolt the manual drive turns)
//               out  /power_tool/status (StringMsg, key=value pairs, 20 Hz)
//                    /power_tool/poses  (StringMsg "name:x,y,z,qw,qx,qy,qz ...": palm, tool_grasp, tool_tip and,
//                                        for checking only, truth_bolt_<id> = each head face; 20 Hz)
//               status keys: attached contact aligned engaged bolt motor chuck_w chuck_angle motor_torque screw_w
//                            manual_torque thread_torque lateral angle_deg axial phase_deg slide spin blocked slides
//                            robot event   (bolt = id of the bolt reported on, -1 none; slides = id:slide,...)
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/int32.pb.h>
#include <gz/msgs/stringmsg.pb.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include <gz/math/Pose3.hh>
#include <gz/msgs/Utility.hh>
#include <gz/plugin/Register.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Collision.hh>
#include <gz/sim/components/ContactSensorData.hh>
#include <gz/sim/components/DetachableJoint.hh>
#include <gz/sim/components/JointAxis.hh>
#include <gz/sim/components/JointForceCmd.hh>
#include <gz/sim/components/JointPosition.hh>
#include <gz/sim/components/JointPositionReset.hh>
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
    boltModel = str("bolt_model", "bolted_flange");
    sdf::ElementPtr own = _sdf->Clone();
    for (sdf::ElementPtr e = own->HasElement("bolt") ? own->GetElement("bolt") : nullptr; e;
         e = e->GetNextElement("bolt"))
    {
      Bolt b;
      b.id = e->Get<int>("id", static_cast<int>(bolts.size())).first;
      b.name = e->Get<std::string>("name", "bolt_" + std::to_string(b.id)).first;
      b.initialSlide = e->Get<double>("initial_slide", 0.0).first;
      bolts.push_back(b);
    }
    if (bolts.empty())
    {
      gzerr << "ScrewToolSystem: no <bolt> in the plugin's SDF\n";
    }
    else
      driveBolt = bolts.front().id;
    headCollisionName = str("head_collision", "head_collision");
    headFace = vec("head_face", Vector3d(-0.012, 0, 0));    // bolt link frame
    screwAxis = vec("screw_axis", Vector3d(1, 0, 0)).Normalized();
    toolModel = str("tool_model", "power_tool");
    toolBaseLinkName = str("tool_base_link", "tool_base_link");
    toolBodyLinkName = str("tool_body_link", "tool_barrel_link");
    chuckJointName = str("chuck_joint", "chuck_joint");
    chuckLinkName = str("chuck_link", "tool_chuck_link");
    socketCollisionPrefix = str("socket_collision", "socket");  // every collision of the chuck link named socket*
    hexSides = std::max(1, _sdf->Get<int>("hex_sides", 6).first);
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
    pitch = num("pitch", 0.0025);
    lateralTol = num("lateral_tolerance", 0.006);
    angleTol = num("angle_tolerance_deg", 6.0) * GZ_PI / 180.0;
    axialTol = num("axial_tolerance", 0.006);
    contactHold = num("contact_debounce", 0.05);
    engageDelay = num("engage_delay", 0.1);
    manualGain = num("manual_gain", 0.05);
    manualMaxTorque = num("manual_max_torque", 1.5);
    motorGain = num("motor_gain", 0.25);           // N m per rad/s: the slope of the torque-speed line
    motorMaxTorque = num("motor_max_torque", 2.0);  // cap on the motor's torque
    slideGain = num("slide_gain", 50.0);
    threadStiffness = num("thread_stiffness", 20.0);  // N m / rad: holds the spin to the slide (no back-driving)
    threadDamping = num("thread_damping", 0.05);
    holdStiffness = num("hold_stiffness", 300.0);  // N m / rad: a bolt at the end of its travel
    holdDamping = num("hold_damping", 1.0);         // N m s / rad (damping * dt / ixx = 0.5 at 1 kHz)
    holdMaxTorque = num("hold_max_torque", 20.0);
    slideLower = num("slide_lower", -0.02);
    slideUpper = num("slide_upper", 0.0);

    node.Subscribe("/power_tool/motor", &ScrewToolSystem::OnMotor, this);
    node.Subscribe("/power_tool/grasp", &ScrewToolSystem::OnGrasp, this);
    node.Subscribe("/screw/drive_vel", &ScrewToolSystem::OnDrive, this);
    node.Subscribe("/screw/drive_bolt", &ScrewToolSystem::OnDriveBolt, this);
    statusPub = node.Advertise<gz::msgs::StringMsg>("/power_tool/status");
    posesPub = node.Advertise<gz::msgs::StringMsg>("/power_tool/poses");
  }

  void PreUpdate(const gz::sim::UpdateInfo &_info, gz::sim::EntityComponentManager &_ecm) override
  {
    if (_info.paused)
      return;
    const double now = std::chrono::duration<double>(_info.simTime).count();
    if (!Resolve(_ecm))
      return;
    double motorCmd, driveCmd, driveStamp;
    int graspReq, driveId;
    {
      std::lock_guard<std::mutex> lk(mtx);
      motorCmd = motor;
      driveCmd = drive;
      driveStamp = driveTime;
      driveId = driveBolt;
      graspReq = graspRequest;
      graspRequest = -1;
      if (std::isnan(driveTime))
        driveTime = driveStamp = now;  // first message: stamp in sim time
    }

    // ---- poses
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

    // ---- the socket against every bolt: across / along its axis, tilt; the bolt reported on is the one the
    // socket is on (engaged), else the nearest across its axis
    struct Rel { Vector3d face, axis; double lateral{1e9}, angle{GZ_PI}, axial{1e9}; Pose3d pose; };
    std::vector<Rel> rel(bolts.size());
    int active = -1;
    for (size_t i = 0; i < bolts.size(); ++i)
    {
      Rel &r = rel[i];
      r.pose = gz::sim::worldPose(bolts[i].link, _ecm);
      r.face = r.pose.CoordPositionAdd(headFace);
      r.axis = r.pose.Rot().RotateVector(screwAxis);
      if (!toolOk)
        continue;
      r.angle = std::acos(std::clamp(tAxis.Dot(r.axis), -1.0, 1.0));
      const Vector3d d = tip - r.face;
      r.axial = -d.Dot(r.axis);                           // > 0: the socket bottom short of the head face
      r.lateral = (d - r.axis * d.Dot(r.axis)).Length();  // distance from the bolt's axis
      if (active < 0 || r.lateral < rel[active].lateral)
        active = static_cast<int>(i);
    }
    if (engagedBolt >= 0 && engagedBolt < static_cast<int>(bolts.size()))
      active = engagedBolt;  // stay with the bolt the socket is on while it is on it

    // ---- contact between the socket and a bolt head (physics contacts)
    int touched = -1;
    if (toolOk)
      for (Entity sc : socketCollisions)
      {
        auto *cs = _ecm.Component<comp::ContactSensorData>(sc);
        if (cs)
          for (const auto &c : cs->Data().contact())
          {
            auto h = headOwner.find((Entity)c.collision1().id());
            if (h == headOwner.end())
              h = headOwner.find((Entity)c.collision2().id());
            if (h != headOwner.end())
            {
              touched = h->second;
              break;
            }
          }
        if (touched >= 0)
          break;
      }
    if (touched >= 0)
    {
      lastContact = now;
      lastContactBolt = touched;
    }
    const bool contact = toolOk && active >= 0 && lastContactBolt == active && now - lastContact <= contactHold;

    // ---- the socket on the active bolt's head: coaxial, seated (tip = socket bottom), hex phase
    double lateral = 1e9, angle = GZ_PI, axial = 1e9, phase = 0;
    if (toolOk && active >= 0)
    {
      const Rel &r = rel[active];
      lateral = r.lateral;
      angle = r.angle;
      axial = r.axial;
      // both hexagons have a flat normal along their link's +y: the angle from the head's to the socket's, about
      // the bolt axis, modulo one side (60 deg)
      auto flat = [&](const gz::math::Quaterniond &q) {
        Vector3d y = q.RotateVector(Vector3d::UnitY);
        return (y - r.axis * y.Dot(r.axis)).Normalized();
      };
      const Vector3d yH = flat(r.pose.Rot()), yS = flat(chuckPose.Rot());
      const double side = 2 * GZ_PI / hexSides;
      phase = std::atan2(r.axis.Dot(yH.Cross(yS)), yH.Dot(yS));
      phase = phase - side * std::floor(phase / side + 0.5);
    }
    const bool aligned = lateral <= lateralTol && angle <= angleTol && std::abs(axial) <= axialTol;
    const bool motorOn = std::abs(motorCmd) > 1e-6;
    // engaged = the socket is on the head (held, coaxial, seated): the hexagons are then locked together
    const bool ready = (attached || !requireGrasp) && aligned;
    if (ready)
    {
      if (std::isnan(readySince))
        readySince = now;
    }
    else
      readySince = std::numeric_limits<double>::quiet_NaN();
    const bool engaged = !std::isnan(readySince) && now - readySince >= engageDelay;
    engagedBolt = engaged ? active : -1;

    // ---- every bolt: thread, manual drive, ends of travel
    const bool manualFresh = !std::isnan(driveCmd) && now - driveStamp < 0.5;
    double aS = 0, aTh = 0, aW = 0, aManual = 0, aThread = 0;
    bool aBlocked = false;
    std::ostringstream slides;
    slides.setf(std::ios::fixed);
    slides.precision(4);
    for (size_t i = 0; i < bolts.size(); ++i)
    {
      Bolt &b = bolts[i];
      const double s = JointValue<comp::JointPosition>(_ecm, b.slide);
      const double th = JointValue<comp::JointPosition>(_ecm, b.spin);
      const double w = JointValue<comp::JointVelocity>(_ecm, b.spin);
      const double sv = JointValue<comp::JointVelocity>(_ecm, b.slide);
      const bool socketOn = engaged && active == static_cast<int>(i);
      // torque on the bolt: only the manual drive (the tool turns it through the contacts)
      double tauManual = 0;
      const bool manual = manualFresh && b.id == driveId && !socketOn;
      if (manual)
        tauManual = std::clamp(manualGain * (driveCmd - w), -manualMaxTorque, manualMaxTorque);
      // the thread works both ways: if the bolt cannot advance (its head pushed against something), it cannot
      // turn. The thread phase: spin = slide * 2 pi / pitch (the start positions are set that way)
      const double thOfS = s * 2 * GZ_PI / pitch, wOfS = sv * 2 * GZ_PI / pitch;
      const double tauThread = -threadStiffness * (th - thOfS) - threadDamping * (w - wOfS);
      double tau = tauManual + tauThread;
      const bool atIn = s >= slideUpper - 2e-4, atOut = s <= slideLower + 2e-4;
      // which way it is being driven: the manual drive, or the motor through the socket on the head
      const double push = manual ? tauManual : (socketOn && motorOn) ? motorCmd : 0.0;
      // blocked only while something pushes it further into the end; a drive the other way frees it at once
      const bool blocked = (atIn && (push > 0 || (push == 0 && w > 1e-3))) ||
                           (atOut && (push < 0 || (push == 0 && w < -1e-3)));
      if (blocked)
      {  // tight (or fully out): the bolt cannot turn further that way (a socket driving it stalls). Held where
         // it stopped by a stiff torque (PD, stable at 1 kHz with the bolt's axial inertia). Not a velocity command:
         // gz-sim's physics ignores one while the joint also has a force command, and adding / removing the two
         // commands as the bolt toggled between held and free (every step right after a stall) went with another
         // bolt being driven now and then.
        if (std::isnan(b.hold))
          b.hold = th;
        tau = std::clamp(-holdStiffness * (th - b.hold) - holdDamping * w, -holdMaxTorque, holdMaxTorque);
      }
      else
        b.hold = std::numeric_limits<double>::quiet_NaN();
      SetCmd<comp::JointForceCmd>(_ecm, b.spin, tau);
      // the thread: slide follows spin
      SetCmd<comp::JointVelocityCmd>(_ecm, b.slide, w * pitch / (2 * GZ_PI) + slideGain * (th * pitch / (2 * GZ_PI) - s));
      if (static_cast<int>(i) == active)
      {
        aS = s;
        aTh = th;
        aW = w;
        aManual = tauManual;
        aThread = tauThread;
        aBlocked = blocked;
      }
      slides << (i ? "," : "") << b.id << ":" << s;
    }

    // ---- the motor: a DC motor's torque-speed line, torque = gain * (w_cmd - w_chuck), capped at
    // +-motor_max_torque: no-load speed w_cmd, stall torque gain * w_cmd (1.6 N m at 1 rev/s), and a command of 0
    // brakes the chuck. A joint torque acts on the barrel too, so whatever the socket pushes against pushes back on
    // the tool body. Explicit, so the chuck's axial inertia (drive train, world file) keeps gain * dt / ixx < 1.
    // (Not a velocity command: in DART that is a constraint, and with the grasp joint holding the tool it set the
    // held tool shaking. Nor joint damping: with the chuck alone light, DART's implicit damping per step is far
    // from d * w once contacts couple it to the bolt, and the motor came out ~10x too weak.)
    double chuckW = 0, chuckAngle = 0, tauMotor = 0;
    if (toolOk)
    {
      chuckW = JointValue<comp::JointVelocity>(_ecm, chuckJoint);
      chuckAngle = JointValue<comp::JointPosition>(_ecm, chuckJoint);
      tauMotor = std::clamp(motorGain * (motorCmd - chuckW), -motorMaxTorque, motorMaxTorque);
      SetCmd<comp::JointForceCmd>(_ecm, chuckJoint, tauMotor);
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
      o << "grasp_msgs=" << gm1 << "/" << gm0 << " attached=" << attached << " contact=" << contact
        << " aligned=" << aligned << " engaged=" << engaged << " bolt=" << (active >= 0 ? bolts[active].id : -1)
        << " motor=" << motorCmd << " chuck_w=" << chuckW << " chuck_angle=" << chuckAngle
        << " motor_torque=" << tauMotor << " screw_w=" << aW << " manual_torque=" << aManual
        << " thread_torque=" << aThread << " lateral=" << lateral << " angle_deg=" << angle * 180 / GZ_PI
        << " axial=" << axial << " phase_deg=" << phase * 180 / GZ_PI << " slide=" << aS << " spin=" << aTh
        << " blocked=" << aBlocked << " slides=" << slides.str() << " robot=" << robotName << " event=" << lastEvent;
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
      // the true head faces, for checking the robot's own estimates (it finds the bolts by their markers)
      for (size_t i = 0; i < bolts.size(); ++i)
        add("truth_bolt_" + std::to_string(bolts[i].id), Pose3d(rel[i].face, rel[i].pose.Rot()));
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

  // the collisions of a link whose names start with _prefix
  std::set<Entity> CollisionsOf(gz::sim::EntityComponentManager &_ecm, Entity _link, const std::string &_prefix)
  {
    std::set<Entity> out;
    for (Entity c : _ecm.ChildrenByComponents(_link, comp::Collision()))
    {
      auto *n = _ecm.Component<comp::Name>(c);
      if (n && n->Data().rfind(_prefix, 0) == 0)
        out.insert(c);
    }
    return out;
  }

  bool Resolve(gz::sim::EntityComponentManager &_ecm)
  {
    if (!boltsOk)
    {
      if (bolts.empty())
        return false;
      Entity m = _ecm.EntityByComponents(comp::Model(), comp::Name(boltModel));
      if (m == kNullEntity)
        return false;
      gz::sim::Model model(m);
      for (Bolt &b : bolts)
      {
        b.slide = model.JointByName(_ecm, b.name + "_slide_joint");
        b.spin = model.JointByName(_ecm, b.name + "_spin_joint");
        b.link = model.LinkByName(_ecm, b.name + "_link");
        if (b.slide == kNullEntity || b.spin == kNullEntity || b.link == kNullEntity)
        {
          gzerr << "ScrewToolSystem: bolt " << b.name << " not found in model " << boltModel << "\n";
          bolts.clear();
          return false;
        }
      }
      headOwner.clear();
      for (size_t i = 0; i < bolts.size(); ++i)
      {
        for (Entity c : CollisionsOf(_ecm, bolts[i].link, headCollisionName))
          headOwner[c] = static_cast<int>(i);
        // the start position, on the thread: spin = slide * 2 pi / pitch
        const double s = std::clamp(bolts[i].initialSlide, slideLower, slideUpper);
        _ecm.SetComponentData<comp::JointPositionReset>(bolts[i].slide, {s});
        _ecm.SetComponentData<comp::JointPositionReset>(bolts[i].spin, {s * 2 * GZ_PI / pitch});
      }
      boltsOk = true;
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
        socketCollisions.clear();
        if (chuckLink != kNullEntity)
          for (Entity c : CollisionsOf(_ecm, chuckLink, socketCollisionPrefix))
            socketCollisions.push_back(c);
        toolOk = toolBaseLink != kNullEntity && toolBodyLink != kNullEntity && chuckJoint != kNullEntity &&
                 !socketCollisions.empty();
        if (toolOk)
          for (Entity c : socketCollisions)
            if (!_ecm.Component<comp::ContactSensorData>(c))
              _ecm.CreateComponent(c, comp::ContactSensorData());  // ask physics for its contacts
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
  void OnDriveBolt(const gz::msgs::Int32 &_m)
  {
    std::lock_guard<std::mutex> lk(mtx);
    driveBolt = _m.data();
  }
  void OnDrive(const gz::msgs::Double &_m)
  {
    std::lock_guard<std::mutex> lk(mtx);
    drive = _m.data();
    driveTime = std::numeric_limits<double>::quiet_NaN();  // stamped in sim time on the next step
  }

  // parameters
  struct Bolt
  {
    int id{0};
    std::string name;
    double initialSlide{0};
    double hold{std::numeric_limits<double>::quiet_NaN()};  // spin angle it is held at (blocked), NaN = free
    Entity slide{kNullEntity}, spin{kNullEntity}, link{kNullEntity};
  };
  std::string boltModel, headCollisionName;
  std::string toolModel, toolBaseLinkName, toolBodyLinkName, chuckJointName, chuckLinkName, socketCollisionPrefix;
  int hexSides{6};
  std::string robotPrefix, palmLinkName, palmParentName;
  Pose3d palmOffset, palmLinkToPalm;
  Vector3d headFace, screwAxis, tipOffset, toolAxis, palmToGrasp;
  Pose3d graspFrame;
  bool requireGrasp{true};
  double graspMaxDist{0.05}, pitch{0.0025}, lateralTol{0.006}, angleTol{0.1}, axialTol{0.006}, contactHold{0.05};
  double engageDelay{0.1}, manualGain{0.05}, manualMaxTorque{1.5}, motorGain{0.25}, motorMaxTorque{2.0};
  double slideGain{50}, slideLower{-0.02}, slideUpper{0.0}, threadStiffness{20}, threadDamping{0.05};
  double holdStiffness{300}, holdDamping{1.0}, holdMaxTorque{20};

  // entities
  std::vector<Bolt> bolts;
  bool boltsOk{false};
  std::map<Entity, int> headOwner;  // head collision -> index in bolts
  std::vector<Entity> socketCollisions;
  Entity toolBaseLink{kNullEntity}, toolBodyLink{kNullEntity}, chuckLink{kNullEntity}, chuckJoint{kNullEntity};
  Entity robotModel{kNullEntity}, palmLink{kNullEntity};
  Entity attachEntity{kNullEntity}, attachedTo{kNullEntity};
  bool toolOk{false};
  std::string robotName{"none"}, lastEvent{"none"};

  // state
  double lastContact{-1e9}, lastPublish{-1e9};
  int lastContactBolt{-1}, engagedBolt{-1};
  double readySince{std::numeric_limits<double>::quiet_NaN()};

  // commands (transport thread)
  std::mutex mtx;
  double motor{0}, drive{std::numeric_limits<double>::quiet_NaN()}, driveTime{-1e9};
  int graspRequest{-1}, driveBolt{0};
  long graspMsgs[2]{0, 0};  // received grasp requests: [false, true]

  gz::transport::Node node;
  gz::transport::Node::Publisher statusPub, posesPub;
};
}  // namespace screw_tool

GZ_ADD_PLUGIN(screw_tool::ScrewToolSystem, gz::sim::System, screw_tool::ScrewToolSystem::ISystemConfigure,
              screw_tool::ScrewToolSystem::ISystemPreUpdate)
GZ_ADD_PLUGIN_ALIAS(screw_tool::ScrewToolSystem, "screw_tool::ScrewToolSystem")
