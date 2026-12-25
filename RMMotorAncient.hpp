#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: RoboMaster CAN 电机驱动，支持旧版 GM6020 电压控制（0x1FF / 0x2FF，±30000）和 M2006 / M3508 电流控制。 / RoboMaster CAN driver for legacy GM6020 voltage control (0x1FF / 0x2FF, ±30000) and M2006 / M3508 current control.
depends:
- id: QDU-Robomaster/Motor
  ref: same-or-dev
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>

#include "Motor.hpp"
#include "can.hpp"
#include "cycle_value.hpp"
#include "latest_snapshot.hpp"
#include "libxr_def.hpp"
#include "libxr_type.hpp"
#include "mutex.hpp"
#include "ramfs.hpp"
#include "thread.hpp"
#include "timebase.hpp"

/**
 * @brief 旧版 GM6020 电压控制与 M2006、M3508 电流控制。
 *        Voltage control for legacy GM6020 and current control for M2006 and M3508.
 *
 * @details 根据型号与反馈 ID 确定控制 ID 与槽位，接收反馈 CAN 帧并解码为
 *          Motor::Feedback；同一 CAN 总线、同一控制 ID 的电机命令拼成一个 8 字节帧，
 *          组内所有已构造的电机在本轮都写入命令后发送。
 *          Determines the control ID and slot from the model and the feedback ID,
 *          receives the feedback CAN frames and decodes them into Motor::Feedback.
 *          Commands of motors on the same CAN bus with the same control ID are packed
 *          into one 8-byte frame, which is sent once every constructed motor of the
 *          group has written its command in the current round.
 */
class RMMotorAncient : public Motor
{
  static constexpr int32_t GM6020_VOLTAGE_LIMIT = 30000;
  static constexpr int32_t ENCODER_RESOLUTION = 8192;
  static constexpr int32_t CURRENT_RESOLUTION = 16384;

 public:
  /**
   * @brief RoboMaster 电机型号。
   *        RoboMaster motor model.
   */
  enum class Model : uint8_t
  {
    MOTOR_NONE = 0,  ///< 未指定型号，控制帧 ID 为 0 Unspecified, control frame ID is 0
    MOTOR_M2006,     ///< M2006
    MOTOR_M3508,     ///< M3508
    MOTOR_GM6020,    ///< 旧版 GM6020 电压控制 Legacy GM6020 voltage control
  };

  /**
   * @brief 构造参数。
   *        Construction parameters.
   */
  struct Param
  {
    Model model;           ///< 电机型号 Motor model
    bool reverse;          ///< 为 true 时反馈与输出取反 True negates feedback and output
    uint16_t feedback_id;  ///< 电机反馈 CAN ID Motor feedback CAN ID
  };

  /**
   * @brief 由反馈 ID 推导出的控制配置。
   *        Control configuration derived from the feedback ID.
   */
  struct ConfigParam
  {
    uint32_t id_feedback;  ///< 反馈帧 ID Feedback frame ID
    uint32_t id_control;   ///< 控制帧 ID Control frame ID
  };

  /**
   * @brief 单个控制组的拼包状态。
   *        Packing state of one control group.
   *
   * @details 一个控制组对应一个 8 字节发送帧，最多容纳 4 个电机，每个电机占 2 字节槽位。
   *          One control group corresponds to one 8-byte transmit frame holding up to 4
   *          motors with a 2-byte slot each.
   */
  struct MotorGroupState
  {
    uint8_t tx_buff[8]{};    ///< 拼包缓存 Packing buffer
    uint8_t pending_mask{};  ///< 本轮已写入命令的成员位图 Members that wrote this round
    uint8_t group_mask{};    ///< 组内已构造的成员位图 Members constructed in the group
    LibXR::Mutex mutex;      ///< 保护本组拼包状态 Protects the packing state
  };

  /**
   * @brief 单条 CAN 总线的共享状态。
   *        Shared state of one CAN bus.
   *
   * @details 以 `LibXR::CAN*` 标识总线，指向同一 CAN 对象的电机共享同一个 BusState。
   *          The bus is identified by `LibXR::CAN*`; motors on the same CAN object
   *          share one BusState.
   */
  struct BusState
  {
    LibXR::CAN* can{};            ///< CAN 对象 CAN object
    MotorGroupState groups[3]{};  ///< 0x200, 0x1FF, 0x2FF
    BusState* next{};             ///< 注册表链表的下一项 Next entry of the registry list
  };

  /**
   * @brief 构造 RMMotorAncient，由型号与反馈 ID 确定控制组和槽位，并注册反馈帧接收回调。
   *        Construct RMMotorAncient, determine the control group and slot from the model
   * and the feedback ID, and register the feedback frame receive callback.
   *
   * @param can_bus 电机所在的 CAN 总线。
   *                CAN bus the motor is attached to.
   * @param param 构造参数。
   *              Construction parameters.
   */
  RMMotorAncient(LibXR::CAN& can_bus,
                 const Param& param = {.model = RMMotorAncient::Model::MOTOR_M3508,
                                       .reverse = false,
                                       .feedback_id = 0x201})
      : param_(param), can_(std::addressof(can_bus))
  {
    reverse_flag_ = param_.reverse ? -1.0f : 1.0f;

    const bool geared =
        param_.model == Model::MOTOR_M2006 || param_.model == Model::MOTOR_M3508;
    if (geared && param_.feedback_id >= 0x201 && param_.feedback_id <= 0x204)
    {
      config_param_.id_control = 0x200;
      index_ = 0;
      num_ = param_.feedback_id - 0x201;
    }
    else if ((geared || param_.model == Model::MOTOR_GM6020) &&
             param_.feedback_id >= 0x205 && param_.feedback_id <= 0x208)
    {
      // 旧版 GM6020 的电压组与 M3508/M2006 扩展组使用相同的帧 ID 和槽位。
      config_param_.id_control = 0x1FF;
      index_ = 1;
      num_ = param_.feedback_id - 0x205;
    }
    else if (param_.model == Model::MOTOR_GM6020 && param_.feedback_id >= 0x209 &&
             param_.feedback_id <= 0x20B)
    {
      config_param_.id_control = 0x2FF;
      index_ = 2;
      num_ = param_.feedback_id - 0x209;
    }
    else
    {
      return;
    }
    config_param_.id_feedback = param_.feedback_id;
    bus_state_ = &GetOrCreateBusState(can_);

    {
      auto& group_state = GetMotorGroupState();
      LibXR::Mutex::LockGuard guard(group_state.mutex);
      if (group_state.group_mask == 0U)
      {
        memset(group_state.tx_buff, 0, sizeof(group_state.tx_buff));
      }
      group_state.pending_mask = 0U;
      group_state.group_mask |= static_cast<uint8_t>(1U << num_);
    }

    auto rx_callback = LibXR::CAN::Callback::Create(
        [](bool in_isr, RMMotorAncient* self, const LibXR::CAN::ClassicPack& pack)
        { RxCallback(in_isr, self, pack); }, this);

    can_->Register(rx_callback, LibXR::CAN::Type::STANDARD,
                   LibXR::CAN::FilterMode::ID_RANGE, config_param_.id_feedback,
                   config_param_.id_feedback);
  }

  /**
   * @brief 使能电机，空实现。
   *        Enable the motor; empty implementation.
   */
  void Enable() override { return; }

  /**
   * @brief 失能电机，输出归零。
   *        Disable the motor by sending zero output.
   */
  void Disable() override { SendNormalized(0.0f); }

  /**
   * @brief 松开电机，输出归零。
   *        Relax the motor by sending zero output.
   */
  void Relax() override { SendNormalized(0.0f); }

  /**
   * @brief 解码最新的反馈帧并更新反馈。
   *        Decode the latest feedback frame and update the feedback.
   *
   * @return 本次收到反馈或连续无反馈次数未超过 255 时为 `ErrorCode::OK`，否则为
   *         `ErrorCode::NO_RESPONSE`。
   *         `ErrorCode::OK` when feedback was received or the count of consecutive calls
   *         without feedback has not exceeded 255, otherwise `ErrorCode::NO_RESPONSE`.
   */
  LibXR::ErrorCode Update() override
  {
    LibXR::CAN::ClassicPack pack;
    bool get_feedback = false;
    if (feedback_frame_.LoadLatest(pack))
    {
      Decode(pack);
      get_feedback = true;
    }

    if (get_feedback)
    {
      no_response_count_ = 0U;
      return LibXR::ErrorCode::OK;
    }

    if (no_response_count_ <= NO_RESPONSE_THRESHOLD)
    {
      ++no_response_count_;
    }

    return no_response_count_ > NO_RESPONSE_THRESHOLD ? LibXR::ErrorCode::NO_RESPONSE
                                                      : LibXR::ErrorCode::OK;
  }

  /**
   * @brief 获取最近一次解码得到的反馈。
   *        Get the most recently decoded feedback.
   *
   * @return 反馈结构体引用。
   *         Reference to the feedback structure.
   */
  const Feedback& GetFeedback() override { return feedback_; }

  /**
   * @brief 下发控制命令，仅处理 `MODE_TORQUE` 与 `MODE_CURRENT`，其余模式被忽略。
   *        Send a control command; only `MODE_TORQUE` and `MODE_CURRENT` are handled,
   *        other modes are ignored.
   *
   * @param cmd 保留原接口，`MODE_CURRENT` 从 `cmd.velocity` 取归一化指令。
   *            两种模式对 GM6020 均只输出电压指令。
   *            Both modes drive GM6020 by voltage only.
   */
  void Control(const MotorCmd& cmd) override
  {
    switch (cmd.mode)
    {
      case ControlMode::MODE_TORQUE:
        TorqueControl(cmd.torque, cmd.reduction_ratio);
        break;
      case ControlMode::MODE_CURRENT:
        SendNormalized(cmd.velocity);
        break;
      default:
        break;
    }
  }

  /**
   * @brief 清除错误，空实现。
   *        Clear errors; empty implementation.
   */
  void ClearError() override { return; }

  /**
   * @brief 保存零点，空实现。
   *        Save the zero point; empty implementation.
   */
  void SaveZeroPoint() override { return; }

 private:
  static constexpr uint16_t NO_RESPONSE_THRESHOLD = 255U;

  uint8_t index_{};  ///< 控制组索引，对应不同控制 ID Control group index
  uint8_t num_{};    ///< 在 8 字节控制帧中的槽位编号 Slot number in the control frame

  float reverse_flag_ = 1.0f;  ///< 方向系数，正向 1，反向 -1 Direction factor, 1 or -1

  Param param_;                   ///< 构造参数副本 Copy of the construction parameters
  ConfigParam config_param_{};    ///< 反馈与控制 ID Feedback and control IDs
  Motor::Feedback feedback_{};    ///< 最近一次解码的反馈 Latest decoded feedback
  uint16_t no_response_count_{};  ///< 连续无反馈计数 Consecutive calls without feedback

  LibXR::CAN* can_;        ///< 所在 CAN 总线 CAN bus of the motor
  BusState* bus_state_{};  ///< 所在总线的共享状态 Shared state of the bus
  LibXR::LatestSnapshot<LibXR::CAN::ClassicPack> feedback_frame_{
      LibXR::CAN::ClassicPack{}};  ///< 最新的反馈帧 Latest feedback frame

  static inline LibXR::Mutex bus_state_registry_mutex_{};  ///< 注册表互斥锁 Registry lock
  static inline BusState* bus_state_registry_head_{};      ///< 注册表头 Registry head

  /**
   * @brief 发送已打包的 CAN 帧。
   *        Send a packed CAN frame.
   *
   * @param tx_pack 待发送的控制帧。
   *                Control frame to send.
   * @return 成功加入 CAN 发送队列时为 true。
   *         True when the frame was queued for transmission.
   */
  bool SendData(const LibXR::CAN::ClassicPack& tx_pack)
  {
    return can_->AddMessage(tx_pack) == LibXR::ErrorCode::OK;
  }

  /**
   * @brief 获取所在控制组的共享状态。
   *        Get the shared state of the control group of this motor.
   *
   * @return 控制组状态引用。
   *         Reference to the control group state.
   */
  MotorGroupState& GetMotorGroupState()
  {
    ASSERT(bus_state_ != nullptr);
    return bus_state_->groups[index_];
  }

  /**
   * @brief CAN 接收回调。
   *        CAN receive callback.
   *
   * @param in_isr 是否在中断上下文中调用。
   *               Whether called from interrupt context.
   * @param self 电机实例。
   *             Motor instance.
   * @param pack 接收到的 CAN 帧。
   *             Received CAN frame.
   *
   * @details 保存最新的反馈帧，覆盖尚未取走的旧帧。
   *          Stores the latest feedback frame, replacing an older frame that has not
   *          been taken.
   */
  static void RxCallback(bool in_isr, RMMotorAncient* self,
                         const LibXR::CAN::ClassicPack& pack)
  {
    UNUSED(in_isr);
    self->feedback_frame_.Store(pack);
  }

  /**
   * @brief 解码反馈帧。
   *        Decode a feedback frame.
   *
   * @param pack 反馈 CAN 帧。
   *             Feedback CAN frame.
   */
  void Decode(LibXR::CAN::ClassicPack& pack)
  {
    uint16_t raw_angle = static_cast<uint16_t>((pack.data[0] << 8) | pack.data[1]);
    int16_t raw_velocity = static_cast<int16_t>((pack.data[2] << 8) | pack.data[3]);
    int16_t raw_current = static_cast<int16_t>((pack.data[4] << 8) | pack.data[5]);
    uint8_t raw_temp = pack.data[6];

    if (param_.reverse)
    {
      feedback_.position = -static_cast<float>(raw_angle) / ENCODER_RESOLUTION *
                           static_cast<float>(LibXR::TWO_PI);
      feedback_.velocity = static_cast<float>(-raw_velocity);
    }
    else
    {
      feedback_.position = static_cast<float>(raw_angle) / ENCODER_RESOLUTION *
                           static_cast<float>(LibXR::TWO_PI);
      feedback_.velocity = static_cast<float>(raw_velocity);
    }

    feedback_.abs_angle = LibXR::CycleValue<float>(feedback_.position);
    feedback_.omega = feedback_.velocity * (static_cast<float>(LibXR::TWO_PI) / 60.0f);
    feedback_.torque = static_cast<float>(raw_current) * KGetTorque() * GetCurrentMAX() /
                       CURRENT_RESOLUTION;
    feedback_.temp = static_cast<float>(raw_temp);
    feedback_.state = 1;
  }

  /**
   * @brief 将命令写入组帧缓存，组内所有成员都已写入时发送整帧。
   *        Write the command into the group frame buffer and send the frame once all
   *        members of the group have written.
   *
   * @param ctrl_cmd 本电机的 16 位控制量。
   *                 16-bit control value of this motor.
   *
   * @details 命令占用字节 `2 * num_` 与 `2 * num_ + 1`；
   *          `pending_mask == group_mask` 时发送。
   *          The command occupies bytes `2 * num_` and `2 * num_ + 1`; the frame is
   *          sent when `pending_mask == group_mask`.
   */
  void PackAndSend(int16_t ctrl_cmd)
  {
    const uint8_t motor_bit = static_cast<uint8_t>(1U << num_);
    bool should_send = false;
    LibXR::CAN::ClassicPack tx_pack{};

    {
      auto& group_state = GetMotorGroupState();
      LibXR::Mutex::LockGuard guard(group_state.mutex);

      group_state.tx_buff[2 * num_] = static_cast<uint8_t>((ctrl_cmd >> 8) & 0xFF);
      group_state.tx_buff[2 * num_ + 1] = static_cast<uint8_t>(ctrl_cmd & 0xFF);
      group_state.pending_mask |= motor_bit;

      if (group_state.group_mask != 0U &&
          group_state.pending_mask == group_state.group_mask)
      {
        tx_pack.id = config_param_.id_control;
        tx_pack.type = LibXR::CAN::Type::STANDARD;
        tx_pack.dlc = 8;
        LibXR::Memory::FastCopy(tx_pack.data, group_state.tx_buff, sizeof(tx_pack.data));

        group_state.pending_mask = 0U;
        should_send = true;
      }
    }

    if (should_send)
    {
      SendData(tx_pack);
    }
  }

 public:
  /**
   * @brief 获取反馈角速度。
   *        Get the feedback angular velocity.
   *
   * @return 角速度，单位 rad/s。
   *         Angular velocity in rad/s.
   */
  float GetOmega() const { return feedback_.omega; }

  /**
   * @brief 按力矩指令计算归一化输出，旧版 GM6020 将其用作电压比例。
   *        Legacy GM6020 uses the normalized torque request as a voltage fraction.
   *
   * @param torque 输出轴目标力矩，单位 N·m。
   *               Target torque at the output shaft in N·m.
   * @param reduction_ratio 减速比。
   *                        Reduction ratio.
   */
  void TorqueControl(float torque, float reduction_ratio)
  {
    SendNormalized(torque / reduction_ratio / KGetTorque() / GetCurrentMAX());
  }

 private:
  // GM6020 输出电压，M3508/M2006 输出电流。
  void SendNormalized(float out)
  {
    if (bus_state_ == nullptr)
    {
      return;
    }

    if (feedback_.temp > 75.0f)
    {
      out = 0.0f;
      XR_LOG_WARN("motor %u high temperature detected",
                  static_cast<unsigned>(param_.feedback_id));
    }

    out = std::clamp(out, -1.0f, 1.0f) * reverse_flag_;
    if (param_.model == Model::MOTOR_GM6020)
    {
      // 保留原有的两步取整，使同一归一化输入产生相同的电压指令。
      constexpr int32_t INPUT_SCALE = 16384;
      const auto input = static_cast<int32_t>(out * INPUT_SCALE);
      PackAndSend(static_cast<int16_t>(input * GM6020_VOLTAGE_LIMIT / INPUT_SCALE));
      return;
    }

    const float scale = param_.model == Model::MOTOR_M2006 ? 10000.0f : 16384.0f;
    PackAndSend(static_cast<int16_t>(out * scale));
  }

  /**
   * @brief 获取型号对应的力矩常数。
   *        Get the torque constant of the model.
   *
   * @return 力矩常数，单位 N·m/A。
   *         Torque constant in N·m/A.
   */
  float KGetTorque()
  {
    switch (param_.model)
    {
      case Model::MOTOR_M2006:
        return 0.005f;
      case Model::MOTOR_M3508:
        return 0.0156224f;
      case Model::MOTOR_GM6020:
        return 0.741f;
      default:
        return 0.0f;
    }
  }

  /**
   * @brief 获取型号对应的最大电流。
   *        Get the maximum current of the model.
   *
   * @return 最大绝对电流，单位 A。
   *         Maximum absolute current in A.
   */
  float GetCurrentMAX()
  {
    switch (param_.model)
    {
      case Model::MOTOR_M2006:
        return 10.0f;
      case Model::MOTOR_M3508:
        return 20.0f;
      case Model::MOTOR_GM6020:
        return 3.0f;
      default:
        return 0.0f;
    }
  }

  /**
   * @brief 在注册表中查找指定 CAN 的共享状态。
   *        Look up the shared state of a CAN object in the registry.
   *
   * @param can CAN 对象指针。
   *            CAN object pointer.
   * @return 对应状态指针，未找到时为 `nullptr`。
   *         Pointer to the state, `nullptr` when not found.
   */
  static BusState* FindBusState(LibXR::CAN* can)
  {
    BusState* state = bus_state_registry_head_;
    while (state != nullptr)
    {
      if (state->can == can)
      {
        return state;
      }
      state = state->next;
    }
    return nullptr;
  }

  /**
   * @brief 获取或创建指定 CAN 的共享总线状态。
   *        Get or create the shared bus state of a CAN object.
   *
   * @param can CAN 对象指针。
   *            CAN object pointer.
   * @return 总线状态引用。
   *         Reference to the bus state.
   *
   * @details 总线以 `LibXR::CAN*` 标识，指向同一 CAN 对象的电机共享同一个拼包状态。
   *          注册表为单链表，状态在初始化阶段分配，运行期不释放。
   *          The bus is identified by `LibXR::CAN*`, so motors on the same CAN object
   *          share one packing state. The registry is a singly linked list; states are
   *          allocated during initialization and are not released at run time.
   */
  static BusState& GetOrCreateBusState(LibXR::CAN* can)
  {
    LibXR::Mutex::LockGuard guard(bus_state_registry_mutex_);
    if (BusState* state = FindBusState(can); state != nullptr)
    {
      return *state;
    }
    auto* state = new BusState{};
    state->can = can;
    state->next = bus_state_registry_head_;
    bus_state_registry_head_ = state;
    return *state;
  }
};
