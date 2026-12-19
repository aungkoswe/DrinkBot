//=============================================================================
// DrinkBot physics-grasp manager (Gazebo Classic 11 world plugin, v14).
//
// Gazebo Classic has no built-in "attach object to gripper" service, so a
// MoveIt-only grasp leaves the physical cup standing on the counter: the
// fingers close, the arm lifts, and the cup stays behind. This plugin
// exposes two ROS 2 services that close the gap:
//
//   /grasp/attach   create a fixed joint  robot_link <-> object_link
//   /grasp/detach   remove that joint again
//
// arm_system calls them around the gripper close/open steps, so the cup is
// rigidly carried by gripper_base_link between PICK_* and PLACE_*.
//
// v13 build/runtime fixes (the v12 plugin could never load):
//   * CMake no longer links gazebo_ros::gazebo_ros -- that imported CMake
//     target does not exist on Humble and aborted the whole colcon build.
//     The plugin now runs a plain rclcpp node on its own executor thread
//     and does not reference any gazebo_ros symbol.
//   * rclcpp::init is called only if it has not happened yet, so the
//     plugin also works with a bare gzserver (no libgazebo_ros_init.so).
//   * Model/link lookup failures list the available names, so a mismatch
//     (e.g. a link swallowed by the URDF->SDF fixed-joint lumping) is
//     immediately visible in the gzserver log instead of a silent fail.
//   * If the requested robot link is missing, the plugin retries with the
//     lumped parent ("link6") before giving up: gripper_base_link is
//     rigidly welded to link6 either way, so carrying the cup on link6 is
//     physically identical to carrying it on gripper_base_link.
//
// v14 compile fix (surfaced only after the v13 CMake fix let gcc run):
//   * The event connection type is gazebo::event::ConnectionPtr, declared
//     in gazebo/common/Event(s).hh despite the gazebo::event namespace.
//     "gazebo::common::ConnectionPtr" never existed, so the v12/v13
//     member declaration failed to compile once compilation was reached.
//
// Joint creation/removal is deferred into the physics thread via the
// WorldUpdateBegin callback (never race the physics stepper); service
// callbacks block (<= 5 s) on a promise that the physics thread fills.
//=============================================================================

#include <chrono>
#include <functional>
#include <future>
#include <map>
#include <memory>
#include <mutex>
#include <queue>
#include <string>
#include <thread>
#include <utility>

#include <gazebo/common/Events.hh>
#include <gazebo/common/common.hh>
#include <gazebo/physics/physics.hh>
#include <rclcpp/executors.hpp>
#include <rclcpp/rclcpp.hpp>

#include <drinkbot_msgs/srv/grasp_attach.hpp>
#include <drinkbot_msgs/srv/grasp_detach.hpp>

namespace drinkbot_grasp
{

class GraspManager : public gazebo::WorldPlugin
{
public:
  struct Result
  {
    bool ok{false};
    std::string message;
  };

  ~GraspManager() override
  {
    if (update_conn_)
    {
      update_conn_.reset();
    }
    if (executor_)
    {
      executor_->cancel();
    }
    if (spin_thread_.joinable())
    {
      spin_thread_.join();
    }
  }

  void Load(gazebo::physics::WorldPtr world, sdf::ElementPtr sdf) override
  {
    (void)sdf;  // the <ros> block in drinkstation.world is informational
    world_ = world;

    // gzserver is normally started with libgazebo_ros_init.so, which has
    // already initialized rclcpp. Initialize it here only if that system
    // plugin is absent, so the world plugin works in every launch setup.
    if (!rclcpp::ok())
    {
      rclcpp::init(0, nullptr);
    }

    node_ = std::make_shared<rclcpp::Node>("gazebo_grasp_manager");

    attach_srv_ = node_->create_service<drinkbot_msgs::srv::GraspAttach>(
      "grasp/attach",
      [this](const std::shared_ptr<drinkbot_msgs::srv::GraspAttach::Request> req,
             std::shared_ptr<drinkbot_msgs::srv::GraspAttach::Response> resp)
      {
        GraspOp op;
        op.type = GraspOp::ATTACH;
        op.robot_model = req->model_name;
        op.robot_link = req->link_name;
        op.object_model = req->object_name;
        op.object_link = req->object_link;
        Result r = Execute(op);
        resp->ok = r.ok;
        resp->message = r.message;
      });

    detach_srv_ = node_->create_service<drinkbot_msgs::srv::GraspDetach>(
      "grasp/detach",
      [this](const std::shared_ptr<drinkbot_msgs::srv::GraspDetach::Request> req,
             std::shared_ptr<drinkbot_msgs::srv::GraspDetach::Response> resp)
      {
        GraspOp op;
        op.type = GraspOp::DETACH;
        op.object_model = req->object_name;
        Result r = Execute(op);
        resp->ok = r.ok;
        resp->message = r.message;
      });

    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor_->add_node(node_);
    spin_thread_ = std::thread([this]() { executor_->spin(); });

    update_conn_ = gazebo::event::Events::ConnectWorldUpdateBegin(
      std::bind(&GraspManager::OnUpdate, this));

    gzmsg << "[drinkbot_grasp] physics grasp manager ready "
             "(services: /grasp/attach, /grasp/detach)\n";
  }

private:
  struct GraspOp
  {
    enum Type { ATTACH, DETACH } type;
    std::string robot_model, robot_link, object_model, object_link;
    std::shared_ptr<std::promise<Result>> promise;
  };

  /// Called from the executor thread: queue the op and wait for the
  /// physics thread to run it during the next world update.
  Result Execute(GraspOp op)
  {
    auto promise = std::make_shared<std::promise<Result>>();
    op.promise = promise;
    {
      std::lock_guard<std::mutex> lock(mtx_);
      queue_.push(std::move(op));
    }
    auto future = promise->get_future();
    if (future.wait_for(std::chrono::seconds(5)) != std::future_status::ready)
    {
      return Result{false,
        "physics thread did not process the request "
        "(simulation paused or overloaded)"};
    }
    return future.get();
  }

  /// Physics thread (WorldUpdateBegin): drain the queue.
  void OnUpdate()
  {
    std::queue<GraspOp> ops;
    {
      std::lock_guard<std::mutex> lock(mtx_);
      ops.swap(queue_);
    }
    while (!ops.empty())
    {
      GraspOp op = std::move(ops.front());
      ops.pop();
      op.promise->set_value(op.type == GraspOp::ATTACH ?
                            DoAttach(op) : DoDetach(op.object_model));
    }
  }

  Result DoAttach(const GraspOp & op)
  {
    auto robot = world_->ModelByName(op.robot_model);
    if (!robot)
    {
      return {false, "robot model '" + op.robot_model +
        "' not found; available models:" + ModelList()};
    }
    auto object = world_->ModelByName(op.object_model);
    if (!object)
    {
      return {false, "object model '" + op.object_model +
        "' not found; available models:" + ModelList()};
    }

    auto parent_link = op.robot_link.empty() ?
                       FirstLink(robot) : robot->GetLink(op.robot_link);
    if (!parent_link)
    {
      // URDF->SDF conversion lumps fixed-joint children into their parent
      // (drinkbot.urdf.xacro disables that for gripper_base_link, but a
      // rebuild without the xacro patch would still hit this). Retry with
      // the lumped parent before failing: gripper_base_link is rigidly
      // welded to link6, so carrying the cup on link6 is equivalent.
      if (robot->GetLink("link6"))
      {
        gzmsg << "[drinkbot_grasp] link '" << op.robot_link <<
          "' not present (fixed-joint lumping); attaching to 'link6'\n";
        parent_link = robot->GetLink("link6");
      }
      else
      {
        return {false, "robot link '" + op.robot_link +
          "' not found in model '" + op.robot_model +
          "'; available links:" + LinkList(robot)};
      }
    }
    auto child_link = op.object_link.empty() ?
                      FirstLink(object) : object->GetLink(op.object_link);
    if (!child_link)
    {
      return {false, "object link '" + op.object_link +
        "' not found in model '" + op.object_model +
        "'; available links:" + LinkList(object)};
    }

    // Idempotency: silently drop a joint still holding this object, so a
    // re-attach (pick retry, stuck order) never double-attaches.
    DoDetach(op.object_model);

    const std::string joint_name = "grasp_" + op.object_model + "_" +
                                   std::to_string(++joint_counter_);
    try
    {
      gazebo::physics::JointPtr joint =
        world_->Physics()->CreateJoint("fixed", robot);
      joint->SetName(joint_name);
      // Lock the CURRENT relative pose -- at the grasp this is exactly the
      // descend pose: cup centred between the fingers, 0.5 mm press per pad.
      joint->Load(parent_link, child_link, ignition::math::Pose3d::Zero);
      joint->Init();
      joints_[op.object_model] = joint;
      gzmsg << "[drinkbot_grasp] attached " << op.object_model << " to "
            << parent_link->GetScopedName() << " (" << joint_name << ")\n";
      return {true, "attached " + op.object_model + " to " + op.robot_link};
    }
    catch (const std::exception & e)
    {
      return {false, std::string("joint creation failed: ") + e.what()};
    }
  }

  Result DoDetach(const std::string & object_model)
  {
    auto it = joints_.find(object_model);
    if (it == joints_.end())
    {
      return {true, "no physics joint for " + object_model};
    }
    gazebo::physics::JointPtr joint = it->second;
    joints_.erase(it);
    if (joint)
    {
      joint->Detach();
    }
    gzmsg << "[drinkbot_grasp] detached " << object_model << "\n";
    return {true, "detached " + object_model};
  }

  static gazebo::physics::LinkPtr FirstLink(
    const gazebo::physics::ModelPtr & model)
  {
    gazebo::physics::Link_V links = model->GetLinks();
    return links.empty() ? gazebo::physics::LinkPtr() : links[0];
  }

  static std::string LinkList(const gazebo::physics::ModelPtr & model)
  {
    std::string names;
    for (const auto & link : model->GetLinks())
    {
      names += " " + link->GetName();
    }
    return names.empty() ? " (none)" : names;
  }

  std::string ModelList() const
  {
    std::string names;
    for (const auto & model : world_->Models())
    {
      names += " " + model->GetName();
    }
    return names.empty() ? " (none)" : names;
  }

  gazebo::physics::WorldPtr world_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
  std::thread spin_thread_;
  rclcpp::Service<drinkbot_msgs::srv::GraspAttach>::SharedPtr attach_srv_;
  rclcpp::Service<drinkbot_msgs::srv::GraspDetach>::SharedPtr detach_srv_;
  gazebo::event::ConnectionPtr update_conn_;
  std::mutex mtx_;
  std::queue<GraspOp> queue_;
  std::map<std::string, gazebo::physics::JointPtr> joints_;
  uint64_t joint_counter_{0};
};

}  // namespace drinkbot_grasp

GZ_REGISTER_WORLD_PLUGIN(drinkbot_grasp::GraspManager)
