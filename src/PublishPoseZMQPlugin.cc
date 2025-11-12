#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/common/Events.hh>
#include <ignition/math/Pose3.hh>
#include <msgpack.hpp>
#include <zmq.hpp>
#include <iostream>
#include <thread>

namespace gazebo
{
  struct PoseMsg
  {
    double x, y, z;
    double roll, pitch, yaw;
    MSGPACK_DEFINE(x, y, z, roll, pitch, yaw);
  };

  class PublishPoseZMQPlugin : public ModelPlugin
  {
  public:
    void Load(physics::ModelPtr model, sdf::ElementPtr _sdf) override
    {
      this->model = model;
      std::cout << "[PublishPoseZMQPlugin] Loaded for model: "
                << model->GetName() << std::endl;

      // Get IP address, port, and topic from SDF, with defaults
      std::string ip_address = "*";  // default: bind to all interfaces
      int port = 5556;
      this->topic = "camera/pose";  // default topic

      if (_sdf->HasElement("ip_address"))
      {
        ip_address = _sdf->Get<std::string>("ip_address");
      }

      if (_sdf->HasElement("port"))
      {
        port = _sdf->Get<int>("port");
      }

      if (_sdf->HasElement("topic"))
      {
        this->topic = _sdf->Get<std::string>("topic");
      }

      // Create ZMQ PUB socket
      this->context = std::make_shared<zmq::context_t>(1);
      this->publisher = std::make_shared<zmq::socket_t>(*this->context, zmq::socket_type::pub);

      // Bind or connect
      std::string address = "tcp://" + ip_address + ":" + std::to_string(port);
      this->publisher->bind(address);
      std::cout << "[ZMQ] Publishing on " << address << " topic: " << this->topic << std::endl;

      // Connect update event
      this->updateConnection = event::Events::ConnectWorldUpdateBegin(
        [this](const common::UpdateInfo &info)
        {
          this->OnUpdate(info);
        });
    }

    void OnUpdate(const common::UpdateInfo & /*info*/)
    {
      ignition::math::Pose3d pose = this->model->WorldPose();
      ignition::math::Vector3d pos = pose.Pos();
      ignition::math::Vector3d rpy = pose.Rot().Euler();

      PoseMsg data{pos.X(), pos.Y(), pos.Z(), rpy.X(), rpy.Y(), rpy.Z()};

      // Serialize with msgpack
      msgpack::sbuffer sbuf;
      msgpack::pack(sbuf, data);

      // Send multipart ZMQ message (topic + data)
      zmq::message_t topic_msg(this->topic.size());
      memcpy(topic_msg.data(), this->topic.data(), this->topic.size());
      zmq::message_t data_msg(sbuf.size());
      memcpy(data_msg.data(), sbuf.data(), sbuf.size());

      this->publisher->send(topic_msg, zmq::send_flags::sndmore);
      this->publisher->send(data_msg, zmq::send_flags::none);
    }

  private:
    physics::ModelPtr model;
    event::ConnectionPtr updateConnection;

    std::shared_ptr<zmq::context_t> context;
    std::shared_ptr<zmq::socket_t> publisher;
    std::string topic;
  };

  GZ_REGISTER_MODEL_PLUGIN(PublishPoseZMQPlugin)
}
