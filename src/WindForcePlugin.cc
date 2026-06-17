#include <gazebo/common/Events.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <ignition/math/Vector3.hh>
#include <msgpack.hpp>
#include <sdf/sdf.hh>
#include <zmq.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <cstdint>
#include <iostream>
#include <map>
#include <memory>
#include <string>

namespace gazebo
{
  namespace
  {
    bool ZmqReceive(zmq::socket_t &socket, zmq::message_t &message, int flags)
    {
#if defined(CPPZMQ_VERSION) && CPPZMQ_VERSION >= 40700
      zmq::recv_flags recvFlags = flags == ZMQ_DONTWAIT ?
        zmq::recv_flags::dontwait : zmq::recv_flags::none;
      zmq::recv_result_t result = socket.recv(message, recvFlags);
      return static_cast<bool>(result);
#else
      return socket.recv(&message, flags);
#endif
    }

    void ZmqSend(zmq::socket_t &socket, zmq::message_t &message, int flags)
    {
#if defined(CPPZMQ_VERSION) && CPPZMQ_VERSION >= 40700
      zmq::send_flags sendFlags = flags == ZMQ_SNDMORE ?
        zmq::send_flags::sndmore : zmq::send_flags::none;
      socket.send(message, sendFlags);
#else
      socket.send(message, flags);
#endif
    }
  }

  class WindForcePlugin : public ModelPlugin
  {
  public:
    void Load(physics::ModelPtr _model, sdf::ElementPtr _sdf) override
    {
      this->model = _model;
      this->link = this->ResolveLink(_sdf);

      if (!this->link)
      {
        gzerr << "[WindForcePlugin] Could not find target link for model "
              << this->model->GetName() << std::endl;
        return;
      }

      this->airDensity = this->ReadSdfDouble(_sdf, "air_density", this->airDensity);
      this->dragCoefficient = this->ReadSdfDouble(_sdf, "drag_coefficient", this->dragCoefficient);
      this->referenceArea = this->ReadSdfDouble(_sdf, "reference_area", this->referenceArea);
      this->maxForce = this->ReadSdfDouble(_sdf, "max_force", this->maxForce);
      this->windDirectionDeg = this->ReadSdfDouble(_sdf, "direction_deg", this->windDirectionDeg);
      this->targetWindKnots = this->ReadSdfDouble(_sdf, "speed_knots", this->targetWindKnots);
      this->rampStartAltitude = this->ReadSdfDouble(_sdf, "ramp_start_altitude", this->rampStartAltitude);
      this->rampEndAltitude = this->ReadSdfDouble(_sdf, "ramp_end_altitude", this->rampEndAltitude);

      const std::string endpoint = this->ReadSdfString(
        _sdf, "control_endpoint", "tcp://127.0.0.1:5570");
      const std::string statusEndpoint = this->ReadSdfString(
        _sdf, "status_endpoint", "tcp://*:5571");
      this->topic = this->ReadSdfString(_sdf, "control_topic", "wind/control");
      this->statusTopic = this->ReadSdfString(_sdf, "status_topic", "wind/status");
      this->statusRate = this->ReadSdfDouble(_sdf, "status_rate", this->statusRate);

      this->context = std::make_shared<zmq::context_t>(1);
      this->subscriber = std::make_shared<zmq::socket_t>(*this->context, ZMQ_SUB);
      this->subscriber->setsockopt(ZMQ_SUBSCRIBE, this->topic.data(), this->topic.size());
      int receiveHighWaterMark = 1;
      this->subscriber->setsockopt(
        ZMQ_RCVHWM, &receiveHighWaterMark, sizeof(receiveHighWaterMark));
      this->subscriber->connect(endpoint);

      this->statusPublisher = std::make_shared<zmq::socket_t>(*this->context, ZMQ_PUB);
      this->statusPublisher->bind(statusEndpoint);

      gzmsg << "[WindForcePlugin] Loaded for model " << this->model->GetName()
            << " link " << this->link->GetScopedName()
            << " control " << endpoint
            << " topic " << this->topic
            << " status " << statusEndpoint
            << " status_topic " << this->statusTopic << std::endl;

      this->updateConnection = event::Events::ConnectWorldUpdateBegin(
        [this](const common::UpdateInfo &info)
        {
          this->OnUpdate(info);
        });
    }

  private:
    physics::LinkPtr ResolveLink(sdf::ElementPtr _sdf) const
    {
      if (_sdf->HasElement("link_name"))
      {
        const std::string linkName = _sdf->Get<std::string>("link_name");
        physics::LinkPtr configuredLink = this->model->GetLink(linkName);
        if (configuredLink)
        {
          return configuredLink;
        }
        gzerr << "[WindForcePlugin] link_name '" << linkName
              << "' was not found; falling back to canonical link." << std::endl;
      }

      return this->model->GetLink();
    }

    static double ReadSdfDouble(sdf::ElementPtr _sdf, const std::string &name, double defaultValue)
    {
      if (_sdf->HasElement(name))
      {
        return _sdf->Get<double>(name);
      }
      return defaultValue;
    }

    static std::string ReadSdfString(
      sdf::ElementPtr _sdf,
      const std::string &name,
      const std::string &defaultValue)
    {
      if (_sdf->HasElement(name))
      {
        return _sdf->Get<std::string>(name);
      }
      return defaultValue;
    }

    static double KnotsToMetersPerSecond(double knots)
    {
      return knots * 0.514444;
    }

    static double Clamp(double value, double minValue, double maxValue)
    {
      return std::max(minValue, std::min(value, maxValue));
    }

    void ReceiveControl()
    {
      if (!this->subscriber)
      {
        return;
      }

      while (true)
      {
        zmq::message_t topicMsg;
        const bool topicResult = ZmqReceive(*this->subscriber, topicMsg, ZMQ_DONTWAIT);
        if (!topicResult)
        {
          return;
        }

        zmq::message_t payloadMsg;
        const bool payloadResult = ZmqReceive(*this->subscriber, payloadMsg, 0);
        if (!payloadResult)
        {
          return;
        }

        try
        {
          msgpack::object_handle handle = msgpack::unpack(
            static_cast<const char *>(payloadMsg.data()), payloadMsg.size());
          std::map<std::string, msgpack::object> data;
          handle.get().convert(data);

          this->ApplyControlValue(data, "speed_knots", this->targetWindKnots);
          this->ApplyControlValue(data, "direction_deg", this->windDirectionDeg);
          this->ApplyControlValue(data, "ramp_start_altitude", this->rampStartAltitude);
          this->ApplyControlValue(data, "ramp_end_altitude", this->rampEndAltitude);
          this->ApplyControlValue(data, "drag_coefficient", this->dragCoefficient);
          this->ApplyControlValue(data, "reference_area", this->referenceArea);
          this->ApplyControlValue(data, "max_force", this->maxForce);
          this->receivedControlCount++;

          gzmsg << "[WindForcePlugin] wind="
                << this->targetWindKnots << " kt direction="
                << this->windDirectionDeg << " deg ramp="
                << this->rampStartAltitude << "..."
                << this->rampEndAltitude << " m" << std::endl;
        }
        catch (const std::exception &ex)
        {
          gzerr << "[WindForcePlugin] Failed to decode wind control: "
                << ex.what() << std::endl;
        }
      }
    }

    void ApplyControlValue(
      const std::map<std::string, msgpack::object> &data,
      const std::string &key,
      double &target)
    {
      auto it = data.find(key);
      if (it != data.end())
      {
        it->second.convert(target);
      }
    }

    double AltitudeScale(double altitude) const
    {
      if (this->rampEndAltitude <= this->rampStartAltitude)
      {
        return altitude >= this->rampEndAltitude ? 1.0 : 0.0;
      }

      return this->Clamp(
        (altitude - this->rampStartAltitude) /
          (this->rampEndAltitude - this->rampStartAltitude),
        0.0,
        1.0);
    }

    void PublishStatus(
      const common::Time &simTime,
      double altitude,
      double windSpeed,
      double relativeSpeed,
      double forceMagnitude)
    {
      if (!this->statusPublisher || this->statusRate <= 0.0)
      {
        return;
      }

      const double period = 1.0 / this->statusRate;
      if (this->lastStatusTime != common::Time::Zero &&
          (simTime - this->lastStatusTime).Double() < period)
      {
        return;
      }
      this->lastStatusTime = simTime;

      msgpack::sbuffer sbuf;
      msgpack::packer<msgpack::sbuffer> pk(&sbuf);
      pk.pack_map(12);
      pk.pack(std::string("altitude_m"));
      pk.pack(altitude);
      pk.pack(std::string("actual_wind_knots"));
      pk.pack(windSpeed / 0.514444);
      pk.pack(std::string("actual_wind_mps"));
      pk.pack(windSpeed);
      pk.pack(std::string("target_wind_knots"));
      pk.pack(this->targetWindKnots);
      pk.pack(std::string("direction_deg"));
      pk.pack(this->windDirectionDeg);
      pk.pack(std::string("ramp_start_altitude"));
      pk.pack(this->rampStartAltitude);
      pk.pack(std::string("ramp_end_altitude"));
      pk.pack(this->rampEndAltitude);
      pk.pack(std::string("relative_speed_mps"));
      pk.pack(relativeSpeed);
      pk.pack(std::string("force_n"));
      pk.pack(forceMagnitude);
      pk.pack(std::string("drag_coefficient"));
      pk.pack(this->dragCoefficient);
      pk.pack(std::string("reference_area"));
      pk.pack(this->referenceArea);
      pk.pack(std::string("received_control_count"));
      pk.pack(this->receivedControlCount);

      zmq::message_t topicMsg(this->statusTopic.size());
      memcpy(topicMsg.data(), this->statusTopic.data(), this->statusTopic.size());
      zmq::message_t payloadMsg(sbuf.size());
      memcpy(payloadMsg.data(), sbuf.data(), sbuf.size());

      ZmqSend(*this->statusPublisher, topicMsg, ZMQ_SNDMORE);
      ZmqSend(*this->statusPublisher, payloadMsg, 0);
    }

    void OnUpdate(const common::UpdateInfo &info)
    {
      this->ReceiveControl();

      const double altitude = this->model->WorldPose().Pos().Z();
      const double windSpeed = this->KnotsToMetersPerSecond(this->targetWindKnots) *
        this->AltitudeScale(altitude);
      const double directionRad = this->windDirectionDeg * M_PI / 180.0;
      const ignition::math::Vector3d windVelocity(
        windSpeed * std::cos(directionRad),
        windSpeed * std::sin(directionRad),
        0.0);
      const ignition::math::Vector3d relativeWind =
        windVelocity - this->link->WorldLinearVel();
      const double relativeSpeed = relativeWind.Length();

      double forceMagnitude = 0.0;
      ignition::math::Vector3d force(0.0, 0.0, 0.0);

      if (windSpeed > 0.0 && relativeSpeed > 1e-6)
      {
        forceMagnitude = this->Clamp(
          0.5 * this->airDensity * this->dragCoefficient *
            this->referenceArea * relativeSpeed * relativeSpeed,
          0.0,
          this->maxForce);
        force = relativeWind.Normalized() * forceMagnitude;
        this->link->AddForce(force);
      }

      this->PublishStatus(
        info.simTime, altitude, windSpeed, relativeSpeed, forceMagnitude);
    }

  private:
    physics::ModelPtr model;
    physics::LinkPtr link;
    event::ConnectionPtr updateConnection;

    std::shared_ptr<zmq::context_t> context;
    std::shared_ptr<zmq::socket_t> subscriber;
    std::shared_ptr<zmq::socket_t> statusPublisher;
    std::string topic;
    std::string statusTopic;
    common::Time lastStatusTime = common::Time::Zero;
    uint64_t receivedControlCount = 0;

    double airDensity = 1.225;
    double dragCoefficient = 1.1;
    double referenceArea = 0.12;
    double maxForce = 80.0;
    double targetWindKnots = 0.0;
    double windDirectionDeg = 0.0;
    double statusRate = 2.0;
    double rampStartAltitude = 0.0;
    double rampEndAltitude = 100.0;
  };

  GZ_REGISTER_MODEL_PLUGIN(WindForcePlugin)
}
