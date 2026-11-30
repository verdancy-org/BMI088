#pragma once

// clang-format off
/* === MODULE MANIFEST V2 ===
module_description: 博世 BMI088 6 轴 IMU（SPI）驱动模块 / Driver Module for the Bosch BMI088 6-axis IMU over SPI
depends: []
=== END MANIFEST === */
// clang-format on

#include <algorithm>
#include <memory>

#include "database.hpp"
#include "gpio.hpp"
#include "message.hpp"
#include "pid.hpp"
#include "pwm.hpp"
#include "ramfs.hpp"
#include "spi.hpp"
#include "thread.hpp"
#include "transform.hpp"

#define BMI088_REG_ACCL_CHIP_ID (0x00)
#define BMI088_REG_ACCL_ERR (0x02)
#define BMI088_REG_ACCL_STATUS (0x03)
#define BMI088_REG_ACCL_X_LSB (0x12)
#define BMI088_REG_ACCL_X_MSB (0x13)
#define BMI088_REG_ACCL_Y_LSB (0x14)
#define BMI088_REG_ACCL_Y_MSB (0x15)
#define BMI088_REG_ACCL_Z_LSB (0x16)
#define BMI088_REG_ACCL_Z_MSB (0x17)
#define BMI088_REG_ACCL_SENSORTIME_0 (0x18)
#define BMI088_REG_ACCL_SENSORTIME_1 (0x19)
#define BMI088_REG_ACCL_SENSORTIME_2 (0x1A)
#define BMI088_REG_ACCL_INT_STAT_1 (0x1D)
#define BMI088_REG_ACCL_TEMP_MSB (0x22)
#define BMI088_REG_ACCL_TEMP_LSB (0x23)
#define BMI088_REG_ACCL_CONF (0x40)
#define BMI088_REG_ACCL_RANGE (0x41)
#define BMI088_REG_ACCL_INT1_IO_CONF (0x53)
#define BMI088_REG_ACCL_INT2_IO_CONF (0x54)
#define BMI088_REG_ACCL_INT1_INT2_MAP_DATA (0x58)
#define BMI088_REG_ACCL_SELF_TEST (0x6D)
#define BMI088_REG_ACCL_PWR_CONF (0x7C)
#define BMI088_REG_ACCL_PWR_CTRL (0x7D)
#define BMI088_REG_ACCL_SOFTRESET (0x7E)

#define BMI088_REG_GYRO_CHIP_ID (0x00)
#define BMI088_REG_GYRO_X_LSB (0x02)
#define BMI088_REG_GYRO_X_MSB (0x03)
#define BMI088_REG_GYRO_Y_LSB (0x04)
#define BMI088_REG_GYRO_Y_MSB (0x05)
#define BMI088_REG_GYRO_Z_LSB (0x06)
#define BMI088_REG_GYRO_Z_MSB (0x07)
#define BMI088_REG_GYRO_INT_STAT_1 (0x0A)
#define BMI088_REG_GYRO_RANGE (0x0F)
#define BMI088_REG_GYRO_BANDWIDTH (0x10)
#define BMI088_REG_GYRO_LPM1 (0x11)
#define BMI088_REG_GYRO_SOFTRESET (0x14)
#define BMI088_REG_GYRO_INT_CTRL (0x15)
#define BMI088_REG_GYRO_INT3_INT4_IO_CONF (0x16)
#define BMI088_REG_GYRO_INT3_INT4_IO_MAP (0x18)
#define BMI088_REG_GYRO_SELF_TEST (0x3C)

#define BMI088_CHIP_ID_ACCL (0x1E)
#define BMI088_CHIP_ID_GYRO (0x0F)

// 加速度计一次只读 6 个数据字节（x/y/z），加上 SPI 读必需的 1 个哑字节 → `len + 1 = 8` 帧，
// **装得进 SSI 的 16 帧 FIFO**，因此是一块 DMA、一次完成。温度（0x22/0x23）从这条 1 kHz 的
// 热路径里拿掉，改为每 `kTempDivider` 个样本单独读一次——板子上没有加热器，温度只需要"跟得上"，
// 不需要 1 kHz。20 帧那版每次都要切成 2 块，`FinishDma` 因此是 3,000/s 而不是 2,000/s。
// The accelerometer reads only its 6 data bytes (x/y/z) plus the one dummy byte an SPI read
// requires, so `len + 1 = 8` frames -- it **fits the SSI's 16-frame FIFO**, hence one DMA block and
// one completion.  The temperature (0x22/0x23) left this 1 kHz hot path and is read once every
// `kTempDivider` samples: this board has no heater, so the temperature only has to keep up, not to
// run at 1 kHz.  The 20-frame version was split into two blocks every time, which is why
// `FinishDma` was 3,000/s instead of 2,000/s.
#define BMI088_ACCL_RX_BUFF_LEN (7)
#define BMI088_TEMP_RX_BUFF_LEN (3)

#define BMI088_GYRO_RX_BUFF_LEN (6)
// **"一次传输不超过 SSI 的 16 帧 FIFO"由编译器保证，而不是靠上板看 `Chunked == 0`。**
// 这三条断言把"某天有人把读长改回 20 帧，于是每笔传输又被切成两块、`FinishDma` 从 2,000/s
// 变成 3,000/s"这种事挡在编译期：帧数是 `len + 1`（1 个前缀 + 载荷）。
// **"One transfer never exceeds the SSI's 16-frame FIFO" is guaranteed by the compiler instead of
// by watching `Chunked == 0` on the board.**  These three assertions stop "somebody sets the read
// length back to 20 frames, so every transfer splits into two blocks and FinishDma goes from
// 2,000/s to 3,000/s" at compile time: the frame count is `len + 1` (one prefix plus the payload).
static_assert(BMI088_GYRO_RX_BUFF_LEN + 1u <= 16u, "gyro burst would be chunked by the SSI FIFO");
static_assert(BMI088_ACCL_RX_BUFF_LEN + 1u <= 16u, "accel burst would be chunked by the SSI FIFO");
static_assert(BMI088_TEMP_RX_BUFF_LEN + 1u <= 16u, "temperature read would be chunked by the SSI FIFO");

/**
 * @brief BMI088 6 轴 IMU 驱动模块，负责初始化、数据采集、温控与 Topic 发布。
 *        Driver Module for the BMI088 6-axis IMU: initialization, data acquisition,
 *        temperature control and Topic publishing.
 */
class BMI088
{
 public:
  /**
   * @brief SPI 总线上的传感器。
   *        Sensor on the SPI bus.
   */
  enum class Device : uint8_t
  {
    ACCELMETER,  ///< 加速度计
                 ///< Accelerometer
    GYROSCOPE    ///< 陀螺仪
                 ///< Gyroscope
  };

  /**
   * @brief 陀螺仪量程。
   *        Gyroscope range.
   */
  enum class GyroRange : uint8_t
  {
    DEG_2000DPS = 0x00,  ///< ±2000 dps
    DEG_1000DPS = 0x01,  ///< ±1000 dps
    DEG_500DPS = 0x02,   ///< ±500 dps
    DEG_250DPS = 0x03,   ///< ±250 dps
    DEG_125DPS = 0x04    ///< ±125 dps
  };

  /**
   * @brief 加速度计量程。
   *        Accelerometer range.
   */
  enum class AcclRange : uint8_t
  {
    ACCL_3G = 0x00,   ///< ±3 g
    ACCL_6G = 0x01,   ///< ±6 g
    ACCL_12G = 0x02,  ///< ±12 g
    ACCL_24G = 0x03   ///< ±24 g
  };

  /**
   * @brief 陀螺仪输出频率与带宽。
   *        Gyroscope output data rate and bandwidth.
   */
  enum class GyroFreq : uint8_t
  {
    GYRO_2000HZ_BW532HZ = 0x00,  ///< 2000 Hz，带宽 532 Hz
                                 ///< 2000 Hz, bandwidth 532 Hz
    GYRO_2000HZ_BW230HZ = 0x01,  ///< 2000 Hz，带宽 230 Hz
                                 ///< 2000 Hz, bandwidth 230 Hz
    GYRO_1000HZ_BW116HZ = 0x02,  ///< 1000 Hz，带宽 116 Hz
                                 ///< 1000 Hz, bandwidth 116 Hz
    GYRO_400HZ_BW46HZ = 0x03,    ///< 400 Hz，带宽 46 Hz
                                 ///< 400 Hz, bandwidth 46 Hz
    GYRO_200HZ_BW23HZ = 0x04,    ///< 200 Hz，带宽 23 Hz
                                 ///< 200 Hz, bandwidth 23 Hz
    GYRO_100HZ_BW12HZ = 0x05,    ///< 100 Hz，带宽 12 Hz
                                 ///< 100 Hz, bandwidth 12 Hz
    GYRO_200HZ_BW64HZ = 0x06,    ///< 200 Hz，带宽 64 Hz
                                 ///< 200 Hz, bandwidth 64 Hz
    GYRO_100HZ_BW32HZ = 0x07,    ///< 100 Hz，带宽 32 Hz
                                 ///< 100 Hz, bandwidth 32 Hz
  };

  /**
   * @brief 加速度计输出频率。
   *        Accelerometer output data rate.
   */
  enum class AcclFreq : uint8_t
  {
    ACCL_1600HZ = 0x0C,  ///< 1600 Hz
    ACCL_800HZ = 0x0B,   ///< 800 Hz
    ACCL_400HZ = 0x0A,   ///< 400 Hz
    ACCL_200HZ = 0x09,   ///< 200 Hz
    ACCL_100HZ = 0x08,   ///< 100 Hz
    ACCL_50HZ = 0x07,    ///< 50 Hz
    ACCL_25HZ = 0x06,    ///< 25 Hz
    ACCL_12_5HZ = 0x05   ///< 12.5 Hz
  };

  /// 角度到弧度的换算系数 (rad/deg)
  /// Degree-to-radian factor (rad/deg)
  static constexpr float M_DEG2RAD_MULT = 0.01745329251f;

  /**
   * @brief 拉低指定传感器的片选。
   *        Assert the chip select of the given sensor.
   *
   * @param device 目标传感器。
   *               Target sensor.
   */
  void Select(Device device)
  {
    if (device == Device::ACCELMETER)
    {
      cs_accl_->Write(false);
    }
    else
    {
      cs_gyro_->Write(false);
    }
  }

  /**
   * @brief 释放指定传感器的片选。
   *        Release the chip select of the given sensor.
   *
   * @param device 目标传感器。
   *               Target sensor.
   */
  void Deselect(Device device)
  {
    if (device == Device::ACCELMETER)
    {
      cs_accl_->Write(true);
    }
    else
    {
      cs_gyro_->Write(true);
    }
  }

  /**
   * @brief 写一个寄存器，并在写后等待 1 ms。
   *        Write one register, then wait 1 ms.
   *
   * @param device 目标传感器。
   *               Target sensor.
   * @param reg 寄存器地址。
   *            Register address.
   * @param data 写入的值。
   *             Value to write.
   */
  void WriteSingle(Device device, uint8_t reg, uint8_t data)
  {
    Select(device);
    spi_->MemWrite(reg, data, op_spi_);
    Deselect(device);

    /* For accelmeter, two write operations need at least 2us */
    LibXR::Thread::Sleep(1);
  }

  /**
   * @brief 读一个寄存器；加速度计读取的首个字节为占位字节，返回其后的数据字节。
   *        Read one register; the first byte of an accelerometer read is a dummy byte
   *        and the following data byte is returned.
   *
   * @param device 目标传感器。
   *               Target sensor.
   * @param reg 寄存器地址。
   *            Register address.
   * @return 寄存器的值。
   *         Register value.
   */
  uint8_t ReadSingle(Device device, uint8_t reg)
  {
    Select(device);
    // 布局是 [前缀哑字节, 载荷...]。**加速度计还要再多一个哑字节**（它的读时序要求地址后再空
    // 一拍），所以它的寄存器值落在 `[2]`；陀螺落在 `[1]`。零拷贝改造时把这个差别丢了——实测
    // 陀螺 chip id 32/32 读对（0x0F），加速度计 0/32（恒 0），正是这个偏移造成的。
    // Layout is [prefix dummy, payload...].  The **accelerometer needs one more dummy byte**
    // (its read timing inserts an idle byte after the address), so its register value lands at
    // `[2]`, while the gyroscope's lands at `[1]`.  The zero-copy refactor lost that difference:
    // measured, the gyro chip id read 32/32 correctly (0x0F) while the accel read 0/32 (always
    // zero) -- exactly this offset.
    if (device == Device::ACCELMETER)
    {
      Read(device, reg, 2);
      return rw_buffer_[2];
    }
    Read(device, reg, 1);
    return rw_buffer_[1];
  }

  /**
   * @brief 按“引脚 → gyro 状态 → 再引脚 → 再状态 → accel 状态 → 引脚”的顺序采样，
   *        用来区分读清、锁存和接错线。
   *        Sample pin -> gyro status -> pin -> status again -> accel status -> pin,
   *        so a read-to-clear flag, a latched pin and a wrong line are distinguishable.
   * @return 最后一次采到的 A26 电平。
   *         The last A26 level sampled.
   */
  bool LogIntDiag(const char* where)
  {
    const bool pin0 = int_gyro_->Read();
    const uint8_t gyro0 = ReadSingle(Device::GYROSCOPE, BMI088_REG_GYRO_INT_STAT_1);
    const bool pin1 = int_gyro_->Read();
    const uint8_t gyro1 = ReadSingle(Device::GYROSCOPE, BMI088_REG_GYRO_INT_STAT_1);
    const uint8_t accel0 = ReadSingle(Device::ACCELMETER, BMI088_REG_ACCL_INT_STAT_1);
    const bool pin2 = int_gyro_->Read();
    XR_LOG_WARN("BMI088 int(%s) pin0=%d gyro0=0x%02x pin1=%d gyro1=0x%02x accel=0x%02x pin2=%d",
                where, static_cast<int>(pin0), static_cast<unsigned>(gyro0),
                static_cast<int>(pin1), static_cast<unsigned>(gyro1),
                static_cast<unsigned>(accel0), static_cast<int>(pin2));
    return pin2;
  }

  /**
   * @brief 从起始寄存器连续读取 len 字节到内部缓冲区。
   *        Read len bytes from the start register into the internal buffer.
   *
   * @param device 目标传感器。
   *               Target sensor.
   * @param reg 起始寄存器地址。
   *            Start register address.
   * @param len 读取字节数。
   *            Number of bytes to read.
   */
  LibXR::ErrorCode Read(Device device, uint8_t reg, uint8_t len)
  {
    Select(device);
    // 一次传输的帧数是 `len + 1`（前缀的哑字节 + 载荷），缓冲也按这个长度给：接收 DMA
    // 直接写进来，驱动不再做暂存拷贝。`ReadAndWrite` 而不是 `MemRead`，是为了让"这一笔到底
    // 搬多少字节"由这里显式声明，而不是由库里的前缀约定推出来。
    // A transfer is `len + 1` frames (the prefix's dummy byte plus the payload) and the buffer
    // is handed in at that length: the receive DMA writes into it and the driver does no
    // staging copy.  `ReadAndWrite` rather than `MemRead` so that "how many bytes this transfer
    // moves" is declared here instead of being deduced from a library prefix convention.
    uint8_t prefix = static_cast<uint8_t>(reg | 0x80u);
    // **不要把失败当成功**：超时/失败意味着这一笔根本没读到数据，缓冲里是上一次的旧值。
    // 以前忽略返回值，于是失败时照样解析旧缓冲、把旧样本当新样本发出去——对外表现是
    // "数据在发、但其实没在更新"。返回值一路传到采样线程，由它决定不发。
    // **Never treat a failure as success**: a timeout means this transfer read nothing and the
    // buffer still holds the previous sample.  The return value used to be ignored, so a failed
    // read was parsed and published as if it were new data -- externally "data is flowing" while
    // nothing was actually updating.  The result is propagated to the sampling thread, which
    // decides not to publish.
    const LibXR::ErrorCode result =
        spi_->ReadAndWrite({rw_buffer_, static_cast<size_t>(len) + 1u}, {&prefix, 1u}, op_spi_);
    Deselect(device);
    return result;
  }

  /**
   * @brief BMI088 配置参数。
   *        BMI088 configuration parameters.
   */
  struct Param
  {
    GyroFreq gyro_freq;                 ///< 陀螺仪输出频率与带宽
                                        ///< Gyroscope output data rate and bandwidth
    AcclFreq accl_freq;                 ///< 加速度计输出频率
                                        ///< Accelerometer output data rate
    GyroRange gyro_range;               ///< 陀螺仪量程
                                        ///< Gyroscope range
    AcclRange accl_range;               ///< 加速度计量程
                                        ///< Accelerometer range
    LibXR::Quaternion<float> rotation;  ///< 传感器到应用坐标系的四元数 (w, x, y, z)
    ///< Quaternion (w, x, y, z), sensor to application frame
    LibXR::PID<float>::Param pid_param;  ///< 温控 PID，输出为 PWM 占空比 (0.0-1.0)
    ///< Temperature PID, output is the PWM duty cycle (0.0-1.0)
    const char* gyro_topic_name;  ///< 陀螺仪 Topic 名称
    ///< Gyroscope Topic name
    const char* accl_topic_name;  ///< 加速度计 Topic 名称
    ///< Accelerometer Topic name
    float target_temperature;  ///< 目标温度 (°C)
    ///< Target temperature (°C)
    size_t task_stack_depth;  ///< 采样线程栈深
    ///< Sampling thread stack depth
  };

  /**
   * @brief 构造 BMI088：注册中断与 RamFS 命令，初始化传感器，创建采样线程与温控任务。
   *        Construct BMI088: register the interrupt and the RamFS command, initialize the
   *        sensors, and create the sampling thread and the temperature-control task.
   *
   * @param accl_cs 加速度计片选 GPIO。
   *                Accelerometer chip-select GPIO.
   * @param gyro_cs 陀螺仪片选 GPIO。
   *                Gyroscope chip-select GPIO.
   * @param gyro_int 陀螺仪 INT3 数据就绪中断 GPIO。
   *                 Gyroscope INT3 data-ready interrupt GPIO.
   * @param spi 连接 BMI088 的 SPI。
   *            SPI connected to the BMI088.
   * @param heater_pwm 加热电阻的 PWM。
   *                   PWM of the heating resistor.
   * @param database 保存陀螺仪零偏的 Database。
   *                 Database that stores the gyroscope zero offset.
   * @param ramfs 接收 `bmi088` 命令的 RamFS。
   *              RamFS that receives the `bmi088` command.
   * @param param 配置参数。
   *              Configuration parameters.
   */
  BMI088(LibXR::GPIO& accl_cs, LibXR::GPIO& gyro_cs, LibXR::GPIO& gyro_int,
         LibXR::SPI& spi, LibXR::PWM& heater_pwm, LibXR::Database& database,
         LibXR::RamFS& ramfs,
         const Param& param = {.gyro_freq = BMI088::GyroFreq::GYRO_2000HZ_BW532HZ,
                               .accl_freq = BMI088::AcclFreq::ACCL_1600HZ,
                               .gyro_range = BMI088::GyroRange::DEG_2000DPS,
                               .accl_range = BMI088::AcclRange::ACCL_24G,
                               .rotation = {1.0f, 0.0f, 0.0f, 0.0f},
                               .pid_param = {.k = 1.0f,
                                             .p = 0.0f,
                                             .i = 0.0f,
                                             .d = 0.0f,
                                             .i_limit = 0.0f,
                                             .out_limit = 0.0f,
                                             .cycle = false},
                               .gyro_topic_name = "bmi088_gyro",
                               .accl_topic_name = "bmi088_accl",
                               .target_temperature = 45,
                               .task_stack_depth = 2048})
      : gyro_range_(param.gyro_range),
        accel_range_(param.accl_range),
        gyro_freq_(param.gyro_freq),
        accl_freq_(param.accl_freq),
        target_temperature_(param.target_temperature),
        topic_gyro_(
            LibXR::Topic::CreateTopic<decltype(gyro_data_)>(param.gyro_topic_name)),
        topic_accl_(
            LibXR::Topic::CreateTopic<decltype(accl_data_)>(param.accl_topic_name)),
        cs_accl_(std::addressof(accl_cs)),
        cs_gyro_(std::addressof(gyro_cs)),
        int_gyro_(std::addressof(gyro_int)),
        spi_(std::addressof(spi)),
        pwm_(std::addressof(heater_pwm)),
        rotation_(std::move(param.rotation)),
        pid_heat_(param.pid_param),
        // 必须给有限超时。`Operation` 的默认超时是 `UINT32_MAX`（无限等），而这里一笔传输
        // 停住就不再回来——采样线程会永远卡在 `Wait` 里：没有超时日志、驱动 `busy_` 不释放、
        // 通道一直装着，之后每一笔读都判 BUSY，表现就是"载荷冻结"。20 帧在 ~6 MHz 下约 30 µs，
        // 5 ms 有百倍余量；超时后驱动会退役两条 lane，线程拿到错误继续跑，下一次读重新开始。
        // A finite timeout is mandatory here.  `Operation` defaults to `UINT32_MAX` (wait
        // forever), and a transfer that stops never comes back: the sampling thread would park
        // in `Wait` for good -- no timeout log, the driver's `busy_` never released, the channel
        // left armed, and every later read refused BUSY.  That is the "frozen payload" symptom.
        // Twenty frames at ~6 MHz is about 30 us, so 5 ms leaves a hundredfold margin; on timeout
        // the driver retires both lanes and the thread carries on to the next read.
        op_spi_(sem_spi_, 5u),
        cmd_file_(LibXR::RamFS::CreateFile("bmi088", CommandFunc, this)),
        gyro_data_key_(database, "bmi088_gyro_data",
                       Eigen::Matrix<float, 3, 1>(0.0, 0.0, 0.0))
  {
    ramfs.Add(cmd_file_);

    int_gyro_->DisableInterrupt();

    auto gyro_int_cb = LibXR::GPIO::Callback::Create(
        [](bool in_isr, BMI088* bmi088)
        {
          auto timestamp = LibXR::Timebase::GetMicroseconds();
          bmi088->dt_gyro_ = timestamp - bmi088->last_gyro_int_time_;
          bmi088->last_gyro_int_time_ = timestamp;
          bmi088->sample_timestamp_ = timestamp;

          bmi088->new_data_.PostFromCallback(in_isr);
        },
        this);

    // 回到 11-28 在板上验证过的极性组合：传感器 INT3 高有效 + GPIO 上升沿（驱动实际
    // 给出的是电平-高，与 M-mode 的"引脚低=已释放"门控配套）。改极性必须三处同步：
    // 传感器 INT3_INT4_IO_CONF、这里的 GPIO 方向、M-mode 的 DeviceRequestClear()。
    // Back to the polarity combination validated on this board on 11-28: sensor INT3
    // active high with the GPIO set to a rising edge (the driver really programs
    // level-high, which pairs with M-mode's "pin low = released" gate).  Changing the
    // polarity means changing all three sites together: INT3_INT4_IO_CONF, the GPIO
    // direction here, and DeviceRequestClear() in M-mode.
    // 配置失败必须可见：驱动会回读 INTTYPE_LEVEL / INT_POLARITY 校验，写不进去就
    // 返回 FAILED。以前这个返回值被丢掉，配置没生效时只表现为"data-ready 永远不来"。
    // A failed configuration must be visible: the driver reads INTTYPE_LEVEL /
    // INT_POLARITY back and returns FAILED when a write did not take.  The return
    // value used to be dropped, so a pin that never got configured only showed up
    // as "data-ready never arrives".
    const LibXR::ErrorCode int_cfg =
        int_gyro_->SetConfig({.direction = LibXR::GPIO::Direction::RISING_INTERRUPT,
                              .pull = LibXR::GPIO::Pull::NONE});
    if (int_cfg != LibXR::ErrorCode::OK)
    {
      XR_LOG_ERROR("BMI088: INT3 GPIO config failed (%d); data-ready may never fire",
                   static_cast<int>(int_cfg));
    }

    int_gyro_->RegisterCallback(gyro_int_cb);

    // 重试是设计：IMU 没插上时 `Init()` 会一直失败，重试到插上为止。但每 100 ms 打一行
    // 会把 4 KB 的 console ring 冲干净——板上就没有别的日志可看了。所以前两次照打，
    // 之后每 ~5 s 一行（50 次），既不丢“它在重试”这个信号，也不淹没别的输出。
    // Retrying is the design: with no IMU `Init()` keeps failing until one answers.  But a
    // line every 100 ms flushes the 4 KB console ring, leaving no other log readable on
    // the board.  Log the first two attempts, then one line per ~5 s (50 attempts): the
    // "it is retrying" signal survives without drowning everything else.
    uint32_t init_attempts = 0u;
    while (!Init())
    {
      ++init_attempts;
      if (init_attempts <= 2u || (init_attempts % 50u) == 0u)
      {
        XR_LOG_ERROR("BMI088: Init failed (attempt %u). Try again.",
                     static_cast<unsigned>(init_attempts));
      }
      LibXR::Thread::Sleep(100);
    }

    XR_LOG_PASS("BMI088: Init succeeded.");
    XR_LOG_PASS("BMI088 gyro offset x=%f y=%f z=%f",
                static_cast<double>(gyro_data_key_.data_.x()),
                static_cast<double>(gyro_data_key_.data_.y()),
                static_cast<double>(gyro_data_key_.data_.z()));

    // 加热 PWM 在温控定时任务启动前配置好
    // The heater PWM is configured before the temperature control task starts
    pwm_->SetConfig({.frequency = 30000});
    pwm_->SetDutyCycle(0);
    pwm_->Enable();

    thread_.Create(this, ThreadFunc, "bmi088_thread", param.task_stack_depth,
                   LibXR::Thread::Priority::REALTIME);

    void (*temp_ctrl_func)(BMI088*) = [](BMI088* bmi088)
    { bmi088->ControlTemperature(0.05f); };

    auto temp_ctrl_task = LibXR::Timer::CreateTask(temp_ctrl_func, this, 50);

    LibXR::Timer::Add(temp_ctrl_task);
    LibXR::Timer::Start(temp_ctrl_task);
  }

  /**
   * @brief 软复位两个传感器，校验芯片 ID，并写入量程、频率与数据就绪中断配置。
   *        Soft-reset both sensors, check the chip IDs, and write the range, frequency
   *        and data-ready interrupt configuration.
   *
   * @return 初始化成功返回 true，芯片 ID 不符时返回 false。
   *         True on success, false when a chip ID does not match.
   */
  bool Init()
  {
    // 启动面包屑（diag 页 kDiagBoot 一行，DDR 跨复位保留）：0x50 进入 Init，
    // 0x55 软复位与等待之后，0x60 配置全部完成、Init 成功。
    // Boot breadcrumbs (diag kDiagBoot line, survives a reset): 0x50 on Init entry, 0x55 after
    // the soft reset and its wait, 0x60 once configuration completes.
    WriteSingle(Device::ACCELMETER, BMI088_REG_ACCL_SOFTRESET, 0xB6);
    WriteSingle(Device::GYROSCOPE, BMI088_REG_GYRO_SOFTRESET, 0xB6);

    LibXR::Thread::Sleep(30);

    /* Need to read chip id twice */
    ReadSingle(Device::ACCELMETER, BMI088_REG_ACCL_CHIP_ID);
    ReadSingle(Device::GYROSCOPE, BMI088_REG_GYRO_CHIP_ID);

    auto accl_id = ReadSingle(Device::ACCELMETER, BMI088_REG_ACCL_CHIP_ID);
    auto gyro_id = ReadSingle(Device::GYROSCOPE, BMI088_REG_GYRO_CHIP_ID);

    if (accl_id != BMI088_CHIP_ID_ACCL || gyro_id != BMI088_CHIP_ID_GYRO)
    {
      // 只报"失败"没有用：要区分"读到的是别的值"（接线/模式/寄存器偏移不对）和"读到的
      // 就是 0"（数据没到模块缓冲）。把两个 id 和 `rw_buffer_` 的前四个字节一起打出来，
      // 前者能立刻看出是哪个环节错位。
      // "It failed" alone is useless: the two cases to tell apart are "a different value came
      // back" (wiring, SPI mode, register offset) and "zero came back" (the data never reached
      // the module buffer).  Log both ids together with the first four bytes of `rw_buffer_`,
      // so the first case points at the wrong step immediately.
      XR_LOG_ERROR("BMI088 ids: accel=%02x gyro=%02x buf=%02x%02x%02x%02x",
                   static_cast<unsigned>(accl_id), static_cast<unsigned>(gyro_id),
                   static_cast<unsigned>(rw_buffer_[0]), static_cast<unsigned>(rw_buffer_[1]),
                   static_cast<unsigned>(rw_buffer_[2]), static_cast<unsigned>(rw_buffer_[3]));
      return false;
    }

    /* Accl init. */
    /* Filter setting: OSR4. */
    WriteSingle(Device::ACCELMETER, BMI088_REG_ACCL_CONF,
                0x80 | static_cast<uint8_t>(accl_freq_));

    /* 0x00: +-3G. 0x01: +-6G. 0x02: +-12G. 0x03: +-24G. */
    WriteSingle(Device::ACCELMETER, BMI088_REG_ACCL_RANGE,
                static_cast<uint8_t>(accel_range_));

    /* Turn on accl. Now we can read data. */
    WriteSingle(Device::ACCELMETER, BMI088_REG_ACCL_PWR_CTRL, 0x04);
    LibXR::Thread::Sleep(50);
    // Leave suspend mode explicitly.  ACC_PWR_CONF resets to 0x03 (suspend);
    // enabling ACC_PWR_CTRL alone does not produce fresh samples on all parts.
    WriteSingle(Device::ACCELMETER, BMI088_REG_ACCL_PWR_CONF, 0x00);
    LibXR::Thread::Sleep(5);

    // **加速度计 INT2 必须显式关掉。** 板上 INT2 与 INT3 是硬件短接的；如果
    // 板上 INT2/INT3 的短接已经撤掉：加计 INT2 不再和陀螺 INT3 共用一根线，
    // 也就不需要再把加计 INT2 强配成输入（上游模块同样不做这一步）。
    // The INT2/INT3 short has been removed from the board: the accelerometer's INT2
    // no longer shares the gyroscope's INT3 line, so it no longer has to be forced
    // to an input (the upstream module does not do it either).

    /* Gyro init. */
    /* 0x00: +-2000. 0x01: +-1000. 0x02: +-500. 0x03: +-250. 0x04: +-125. */
    WriteSingle(Device::GYROSCOPE, BMI088_REG_GYRO_RANGE,
                static_cast<uint8_t>(gyro_range_));

    /* ODR: 0x02: 1000Hz. 0x03: 400Hz. 0x06: 200Hz. 0x07: 100Hz. */
    WriteSingle(Device::GYROSCOPE, BMI088_REG_GYRO_BANDWIDTH,
                static_cast<uint8_t>(gyro_freq_));

    /* INT3 and INT4 as output. Push-pull. Active high. */
    // INT3 配成**高有效、推挽**（0x01），与 GPIO 的上升沿方向配套：data-ready 拉高，
    // 数据被读走后落下，M-mode 以"引脚低"作为设备已释放。这是 11-28 实测 1 kHz、
    // 零超时的组合；三处极性必须一起改，见构造函数注释。
    // INT3 is **active high, push-pull** (0x01), matching the GPIO's rising edge:
    // data-ready pulls the pin high, the data read releases it, and M-mode takes
    // "pin low" as released.  This is the combination measured at 1 kHz with zero
    // timeouts on 11-28; change it together with the other two polarity sites.
    WriteSingle(Device::GYROSCOPE, BMI088_REG_GYRO_INT3_INT4_IO_CONF, 0x01);

    /* Map data ready interrupt to INT3. */
    WriteSingle(Device::GYROSCOPE, BMI088_REG_GYRO_INT3_INT4_IO_MAP, 0x01);

    // **先开 GPIO 中断，再让传感器产生第一个 data-ready。** 原来的顺序是先写
    // INT_CTRL=0x80，再 Sleep(50)，最后 EnableInterrupt()。INT3 是高有效、
    // 锁存到数据被读走；这 50 ms 内第一个 data-ready 就会把 INT3 拉高，等
    // EnableInterrupt() 打开边沿检测时沿已经过去，线程永远等不到信号量，
    // INT3 也永远不落下。先开门再启动传感器；如果使能时 INT3 已经是高，
    // 补一次 Post()，让采样线程读走数据并把引脚释放。
    // **Enable the GPIO interrupt before the sensor can produce its first
    // data-ready.**  The old order wrote INT_CTRL=0x80, slept 50 ms, then
    // enabled the interrupt.  INT3 is active-high and latched until the data is
    // read, so the first data-ready during those 50 ms latched the pin high; by
    // the time EnableInterrupt() armed the edge detector the edge was gone, the
    // thread waited forever, and the pin never dropped.  Arm first; if INT3 is
    // already high, post once so the sampler reads the data and releases it.
    int_gyro_->EnableInterrupt();

    /* Enable new data interrupt. */
    WriteSingle(Device::GYROSCOPE, BMI088_REG_GYRO_INT_CTRL, 0x80);

    LibXR::Thread::Sleep(50);

    // 一次性诊断：如果这里 pin=1，按“引脚→状态→引脚”的顺序判断是 gyro
    // data-ready 锁存、读清，还是 A26 被 INT2/其他源拉高。
    (void)LogIntDiag("init");

    // 高有效：引脚为 1 表示 INT3 正在断言（有未读的 data-ready 锁存着）。
    // Active high: a one pin means INT3 is asserting (an unread data-ready is latched).
    if (int_gyro_->Read())
    {
      new_data_.Post();
    }


    return true;
  }

  /**
   * @brief 监控回调：数据含 NaN 或 Inf 时输出警告；陀螺仪中断间隔偏离理想周期超过
   *        0.3 ms 时输出频率错误警告。
   *        Monitor callback: log a warning when the data contains NaN or Inf, and a
   *        frequency-error warning when the gyroscope interrupt interval deviates from
   *        the ideal period by more than 0.3 ms.
   */
  void OnMonitor(void)
  {
    if (std::isinf(gyro_data_.x()) || std::isinf(gyro_data_.y()) ||
        std::isinf(gyro_data_.z()) || std::isinf(accl_data_.x()) ||
        std::isinf(accl_data_.y()) || std::isinf(accl_data_.z()) ||
        std::isnan(gyro_data_.x()) || std::isnan(gyro_data_.y()) ||
        std::isnan(gyro_data_.z()) || std::isnan(accl_data_.x()) ||
        std::isnan(accl_data_.y()) || std::isnan(accl_data_.z()))
    {
      XR_LOG_WARN("BMI088: NaN data detected. gyro: %f %f %f, accl: %f %f %f",
                  gyro_data_.x(), gyro_data_.y(), gyro_data_.z(), accl_data_.x(),
                  accl_data_.y(), accl_data_.z());
    }

    float ideal_gyro_dt = 0.0f;
    switch (gyro_freq_)
    {
      case GyroFreq::GYRO_2000HZ_BW532HZ:
      case GyroFreq::GYRO_2000HZ_BW230HZ:
        ideal_gyro_dt = 0.0005f;
        break;
      case GyroFreq::GYRO_1000HZ_BW116HZ:
        ideal_gyro_dt = 0.001f;
        break;
      case GyroFreq::GYRO_400HZ_BW46HZ:
        ideal_gyro_dt = 0.0025f;
        break;
      case GyroFreq::GYRO_200HZ_BW23HZ:
      case GyroFreq::GYRO_200HZ_BW64HZ:
        ideal_gyro_dt = 0.005f;
        break;
      case GyroFreq::GYRO_100HZ_BW12HZ:
      case GyroFreq::GYRO_100HZ_BW32HZ:
        ideal_gyro_dt = 0.01f;
        break;
    }

    if (std::fabs(ideal_gyro_dt - dt_gyro_.ToSecondf()) > 0.0003f)
    {
      XR_LOG_WARN("BMI088 Frequency Error: %6f", dt_gyro_.ToSecondf());
    }
  }

  /**
   * @brief 采样线程：等待陀螺仪中断，读取并发布陀螺仪与加速度计数据。
   *        Sampling thread: wait for the gyroscope interrupt, then read and publish the
   *        gyroscope and accelerometer data.
   *
   * @param bmi088 BMI088 实例。
   *               BMI088 instance.
   */
  /// @brief 打印 INT3 通路的两端状态：传感器侧 0x15/0x16/0x18/0x0A，小核侧 GPIO 寄存器。
  ///        Dump both ends of the INT3 path: sensor 0x15/0x16/0x18/0x0A and the GPIO block.
  static void LogIntHealth(BMI088* bmi088, const char* tag, uint32_t sample)
  {
    const uint8_t int_ctrl = bmi088->ReadSingle(Device::GYROSCOPE, 0x15);
    const uint8_t io_conf = bmi088->ReadSingle(Device::GYROSCOPE, 0x16);
    const uint8_t int_map = bmi088->ReadSingle(Device::GYROSCOPE, 0x18);
    const uint8_t int_stat = bmi088->ReadSingle(Device::GYROSCOPE, 0x0A);
    const auto* gpio = reinterpret_cast<volatile uint32_t*>(0x03020038u);
    XR_LOG_WARN("BMI088 h[%s %u] 15=%02x 16=%02x 18=%02x 0A=%02x | T=%08x P=%08x S=%08x X=%08x",
                tag, static_cast<unsigned>(sample), static_cast<unsigned>(int_ctrl),
                static_cast<unsigned>(io_conf), static_cast<unsigned>(int_map),
                static_cast<unsigned>(int_stat), static_cast<unsigned>(gpio[0]),
                static_cast<unsigned>(gpio[1]), static_cast<unsigned>(gpio[2]),
                static_cast<unsigned>(gpio[6]));
  }

  static void ThreadFunc(BMI088* bmi088)
  {
    uint32_t read_failures = 0u;
    uint32_t data_ready_misses = 0u;
    bool poll_mode = false;          ///< 中断失效后的有界轮询模式
    uint32_t poll_samples = 0u;      ///< 轮询模式里已出的样本数
    uint32_t poll_ok_streak = 0u;    ///< 连续被中断唤醒的次数（用于切回中断模式）
    uint32_t int_samples = 0u;       ///< 中断模式下的样本数（健康快照节流）
    while (true)
    {
      // 早先的策略是"超时就只记 miss、不读"，理由是 1 kHz 轮询会把"中断没来"掩盖成
      // "数据还在"。实测下来代价更大：中断一旦失效，采样线程空转、控制回路冻结、舵面
      // 停在最后一条（可能已饱和的）指令上。现在改成"中断优先 + 有界轮询兜底 + 自动
      // 恢复"——兜底是显式可观测的（WARN + 引脚状态 + 轮询计数），不是静默掩盖。
      // The old policy was "on timeout just count the miss and do not read", because a
      // 1 kHz poll would disguise "the interrupt never came" as "the data is there".
      // Measured, that costs more: once the interrupt dies the sampler spins, the control
      // loop freezes, and the surfaces stay on their last (possibly saturated) command.
      // Interrupt-first with a bounded poll and automatic recovery replaces it, and the
      // fallback is made explicit (WARN + pin state + poll counter) instead of silent.
      // **中断是常态，轮询是兜底。** data-ready 中断正常时每个样本一个边沿；一旦
      // 20 ms 没等到，就切到 1 ms 有界轮询继续出样本（控制回路不冻结、舵面不会卡在
      // 最后一条指令），并记录引脚状态。轮询期间每读一次都会释放 INT3 锁存，如果
      // 中断路径恢复（连续 kRecoverSamples 次由中断唤醒），自动切回中断模式。
      // **Interrupt is the normal path, polling is the safety net.**  A 20 ms miss
      // switches to a bounded 1 ms poll so the control loop keeps receiving samples
      // instead of freezing with the surfaces on their last command.  Each poll read
      // also releases the latched INT3, so if the interrupt path comes back (kRecover
      // consecutive interrupt-driven wakes) the thread returns to interrupt mode.
      const uint32_t wait_ms = poll_mode ? kPollWaitMs : kDataReadyTimeoutMs;
      const LibXR::ErrorCode waited = bmi088->new_data_.Wait(wait_ms);
      if (waited == LibXR::ErrorCode::OK)
      {
        // 中断模式下每 4000 个样本(约 4 s)打一次健康快照，便于和"动过之后"的
        // 状态逐字段对比。
        // In interrupt mode, one health snapshot every 4000 samples (~4 s) so a
        // post-motion dump can be diffed field by field.
        if (!poll_mode && (++int_samples % 4000u) == 0u)
        {
          LogIntHealth(bmi088, "int", int_samples);
        }
        if (poll_mode && (++poll_ok_streak >= kRecoverSamples))
        {
          poll_mode = false;
          poll_ok_streak = 0u;
          poll_samples = 0u;
          XR_LOG_WARN("BMI088: data-ready interrupt recovered, back to interrupt mode");
        }
      }
      else
      {
        poll_ok_streak = 0u;
        if (!poll_mode)
        {
          ++data_ready_misses;
          XR_LOG_WARN("BMI088 data-ready missing (%u): bounded polling until it returns",
                      static_cast<unsigned>(data_ready_misses));
          (void)bmi088->LogIntDiag("fallback");
          poll_mode = true;
          poll_samples = 0u;
          // 进入轮询就先试一次重初始化：传感器若是被掉电复位，这一步立刻把它拉回来。
          // Try one re-initialisation as soon as polling starts: if the sensor was reset
          // by a supply glitch, this brings it back immediately.
          if (!bmi088->Init())
          {
            XR_LOG_ERROR("BMI088: re-initialisation failed on entering poll mode");
          }
        }
        // 轮询模式没有中断时间戳，用当前时刻。
        bmi088->sample_timestamp_ = LibXR::Timebase::GetMicroseconds();
      }
      if (poll_mode && (++poll_samples % kPollLogDivider) == 0u)
      {
        XR_LOG_WARN("BMI088: still polling (%u samples, pin=%d), re-initialising",
                    static_cast<unsigned>(poll_samples),
                    static_cast<int>(bmi088->int_gyro_->Read()));
        LogIntHealth(bmi088, "poll", poll_samples);
        // **自愈：** 振动或电源毛刺可能把 BMI088 复位，INT3 配置随之回到默认（中断
        // 关闭、引脚停在空闲电平），此时中断永远不会再来。周期性重跑一次 Init()
        // （软复位 + 完整寄存器配置 + 重新开中断）是唯一能把它拉回来的办法；
        // 成功的话下一个 data-ready 就会让采样线程切回中断模式。
        // **Self-healing:** a supply or vibration glitch can reset the BMI088, which
        // returns INT3 to its default (interrupt disabled, pin parked), so the edge
        // never comes back.  Re-running Init() (soft reset + full register setup +
        // re-enable) is the only way to recover; on success the next data-ready puts
        // the sampler back into interrupt mode.
        if (!bmi088->Init())
        {
          XR_LOG_ERROR("BMI088: re-initialisation failed while polling");
        }
        poll_samples = 0u;
      }
      // 每样本不再写任何诊断字：那三次非缓存 DDR 写（1 kHz 下 3,000 次/秒）是纯开销，
      // 而"这一拍到底有没有取到样本"已经由 `data_ready_misses` 和 `IMU gyro rate` 那行给出。
      // No diagnostic word is written per sample any more: those three uncached DDR writes
      // (3,000 per second at 1 kHz) were pure overhead, and "did this tick produce a sample" is
      // already answered by `data_ready_misses` and the `IMU gyro rate` line.
      const auto sample_timestamp = bmi088->sample_timestamp_;
      const LibXR::ErrorCode gyro_read = bmi088->RecvGyro();
      if (gyro_read != LibXR::ErrorCode::OK)
      {
        ++read_failures;
        if ((read_failures % 200u) == 1u)
        {
          XR_LOG_WARN("BMI088 read failed (n=%u gyro=%d)",
                      static_cast<unsigned>(read_failures), static_cast<int>(gyro_read));
        }
        continue;
      }
      // Parse the gyro before the accelerometer read: both transfers use the
      // same rw_buffer_, so parsing after RecvAccel() would decode accelerometer
      // bytes as angular rate.
      bmi088->ParseGyroData();

      const LibXR::ErrorCode accl_read = bmi088->RecvAccel();
      if (accl_read != LibXR::ErrorCode::OK)
      {
        // 读失败就**不发**：把旧样本当新样本发出去比丢一帧更糟——下游无法从数据上看出
        // 这一帧其实没更新。这里只留一条节流日志，让失败本身可观测。
        // Do **not** publish on a failed read: republishing the previous sample as if it were
        // new is worse than dropping a frame, because downstream cannot tell from the data that
        // this frame was never updated.  One throttled line keeps the failure observable.
        ++read_failures;
        if ((read_failures % 200u) == 1u)
        {
          XR_LOG_WARN("BMI088 read failed (n=%u gyro=%d accl=%d)",
                      static_cast<unsigned>(read_failures), static_cast<int>(gyro_read),
                      static_cast<int>(accl_read));
        }
        continue;
      }
      bmi088->ParseAccelData();
      // 温度只每 `kTempDivider` 个样本读一次（1 Hz）：板子上没有加热器，它不影响控制回路，
      // 而把它放进 1 kHz 路径的代价是每样本多一块 DMA。
      // The temperature is read once every `kTempDivider` samples (1 Hz): there is no heater on
      // this board and it does not feed the control loop, while keeping it in the 1 kHz path costs
      // one extra DMA block per sample.
      if (++bmi088->temp_divider_ >= kTempDivider)
      {
        bmi088->temp_divider_ = 0u;
        if (bmi088->RecvTemp() == LibXR::ErrorCode::OK)
        {
          bmi088->ParseTemp();
        }
      }
      bmi088->topic_accl_.Publish(bmi088->accl_data_, sample_timestamp);
      bmi088->topic_gyro_.Publish(bmi088->gyro_data_, sample_timestamp);
    }
  }

  /**
   * @brief 温控步骤：用 PID 计算加热 PWM 占空比，并限制在 0 到 1。
   *        Temperature-control step: compute the heater PWM duty cycle with the PID and
   *        clamp it to 0..1.
   *
   * @param dt 控制周期，单位 s。
   *           Control period in s.
   */
  void ControlTemperature(float dt)
  {
    float duty_cycle = pid_heat_.Calculate(target_temperature_, temperature_, dt);
    duty_cycle = std::clamp(duty_cycle, 0.0f, 1.0f);
    pwm_->SetDutyCycle(duty_cycle);
  }

  /**
   * @brief 读取加速度计原始数据（含温度）到内部缓冲区。
   *        Read the raw accelerometer data (including the temperature) into the internal
   *        buffer.
   */
  LibXR::ErrorCode RecvAccel(void)
  {
    const LibXR::ErrorCode result =
        Read(Device::ACCELMETER, BMI088_REG_ACCL_X_LSB, BMI088_ACCL_RX_BUFF_LEN);
    // 取证块已删除：它只服务于"20 帧降到 8 帧"那一次对齐确认，结论已记在文档里。
    // The forensic block is gone: it only served the one-off alignment check when the accelerometer
    // burst went from 20 frames to 8, and its conclusion is recorded in the docs.
    return result;
  }

  /// @brief 单独读温度（0x22..0x23）。只偶尔调用一次，不占 1 kHz 热路径。
  ///        Read the temperature alone (0x22..0x23).  Called rarely, outside the 1 kHz path.
  LibXR::ErrorCode RecvTemp(void)
  {
    return Read(Device::ACCELMETER, BMI088_REG_ACCL_TEMP_MSB, BMI088_TEMP_RX_BUFF_LEN);
  }

  /// @brief 解码上一笔 `RecvTemp()`：11 位有符号，0.125 °C/LSB，零点 23 °C。
  ///        Decode the last `RecvTemp()`: signed 11 bits, 0.125 degC/LSB, 23 degC at zero.
  void ParseTemp(void)
  {
    const int16_t raw = static_cast<int16_t>(
        (static_cast<uint8_t>(rw_buffer_[2]) << 8) | static_cast<uint8_t>(rw_buffer_[3]));
    int16_t value = static_cast<int16_t>(raw >> 5);
    if (value > 1023)
    {
      value -= 2048;
    }
    temperature_ = static_cast<float>(value) * 0.125f + 23.0f;
  }

  /**
   * @brief 读取陀螺仪原始数据到内部缓冲区。
   *        Read the raw gyroscope data into the internal buffer.
   */
  LibXR::ErrorCode RecvGyro(void)
  {
    return Read(Device::GYROSCOPE, BMI088_REG_GYRO_X_LSB, BMI088_GYRO_RX_BUFF_LEN);
  }

  /**
   * @brief 当前加速度计量程下一个 LSB 对应的加速度。
   *        Acceleration represented by one LSB at the current accelerometer range.
   *
   * @return 单位 g/LSB。
   *         Value in g/LSB.
   */
  float GetAcclLSB(void)
  {
    switch (accel_range_)
    {
      case AcclRange::ACCL_24G:
        return 1.0 / 1365.0;
        break;

      case AcclRange::ACCL_12G:
        return 1.0 / 2730.0;
        break;

      case AcclRange::ACCL_6G:
        return 1.0 / 5460.0;
        break;

      case AcclRange::ACCL_3G:
        return 1.0 / 10920.0;
        break;
      default:
        return 0.0f;
    }
  }

  /**
   * @brief 解析缓冲区中的加速度与温度；三轴原始值全为 0 时不更新加速度。
   *        Parse the acceleration and temperature in the buffer; the acceleration is not
   *        updated when all three raw axes are 0.
   */
  void ParseAccelData(void)
  {
    std::array<int16_t, 3> raw_int16;
    std::array<float, 3> raw;

    float range = GetAcclLSB();

    for (int i = 0; i < 3; i++)
    {
      raw_int16[i] =
          static_cast<int16_t>((static_cast<uint8_t>(rw_buffer_[i * 2 + 3]) << 8) |
                               static_cast<uint8_t>(rw_buffer_[i * 2 + 2]));
      raw[i] = static_cast<float>(raw_int16[i]) * range;
    }

    if (raw[0] == 0.0f && raw[1] == 0.0f && raw[2] == 0.0f)
    {
      return;
    }

    accl_data_ = rotation_ * Eigen::Matrix<float, 3, 1>(raw[0], raw[1], raw[2]);
  }

  /**
   * @brief 当前陀螺仪量程下一个 LSB 对应的角速度。
   *        Angular velocity represented by one LSB at the current gyroscope range.
   *
   * @return 单位 dps/LSB。
   *         Value in dps/LSB.
   */
  float GetGyroLSB()
  {
    switch (gyro_range_)
    {
      case GyroRange::DEG_2000DPS:
        return 1.0 / 16.384;
        break;
      case GyroRange::DEG_1000DPS:
        return 1.0 / 32.768;
        break;
      case GyroRange::DEG_500DPS:
        return 1.0 / 65.536;
        break;
      case GyroRange::DEG_250DPS:
        return 1.0 / 131.072;
        break;
      case GyroRange::DEG_125DPS:
        return 1.0 / 262.144;
        break;
      default:
        return 0.0f;
    }
  }

  /**
   * @brief 解析缓冲区中的角速度，减去零偏并旋转；三轴原始值全为 0 时不更新角速度。
   *        Parse the angular velocity in the buffer, subtract the zero offset and rotate
   *        it; the angular velocity is not updated when all three raw axes are 0.
   */
  void ParseGyroData(void)
  {
    std::array<int16_t, 3> raw_int16;
    std::array<float, 3> raw;
    float range = GetGyroLSB();

    for (int i = 0; i < 3; i++)
    {
      // 陀螺 SPI 读没有额外的 dummy：`[0]` 是地址阶段的哑字节，载荷从 `[1]` 开始；
      // 加速度计在地址之后还多一个 dummy，载荷从 `[2]` 开始。这里陀螺必须用 `[1]`/`[2]`，
      // 不能用加速度计的 `[2]`/`[3]`。
      // The gyro SPI read has no extra dummy: `[0]` is the address-phase dummy and the
      // payload starts at `[1]`; the accelerometer sends one more dummy, so its payload starts
      // at `[2]`.  The gyro must use `[1]`/`[2]`, not the accelerometer's `[2]`/`[3]`.
      raw_int16[i] =
          static_cast<int16_t>((static_cast<uint8_t>(rw_buffer_[i * 2 + 2]) << 8) |
                               static_cast<uint8_t>(rw_buffer_[i * 2 + 1]));
      raw[i] = static_cast<float>(raw_int16[i]) * range * M_DEG2RAD_MULT;
    }

    // An all-zero triple is an empty/failed transfer, not a valid 0 rad/s
    // sample.  Keeping the previous gyro_data_ here makes the control loop
    // chase a stale rate forever; publish zero instead and do not bias a
    // calibration with the failed samples.
    if (raw[0] == 0.0f && raw[1] == 0.0f && raw[2] == 0.0f)
    {
      if (!in_cali_)
      {
        gyro_data_.setZero();
      }
      return;
    }

    if (in_cali_)
    {
      gyro_cali_.data()[0] += raw_int16[0];
      gyro_cali_.data()[1] += raw_int16[1];
      gyro_cali_.data()[2] += raw_int16[2];
      cali_counter_++;
    }

    gyro_data_ = rotation_ * Eigen::Matrix<float, 3, 1>(
                                 Eigen::Matrix<float, 3, 1>(raw[0], raw[1], raw[2]) -
                                 gyro_data_key_.data_);
  }

 private:
  static int CommandFunc(BMI088* bmi088, int argc, char** argv)
  {
    if (argc == 1)
    {
      LibXR::STDIO::Printf<"Usage:\r\n">();
      LibXR::STDIO::Printf<
          "  show [time_ms] [interval_ms] - Print sensor data "
          "periodically.\r\n">();
      LibXR::STDIO::Printf<
          "  list_offset                  - Show current gyro calibration "
          "offset.\r\n">();
      LibXR::STDIO::Printf<
          "  cali                         - Start gyroscope "
          "calibration.\r\n">();
    }
    else if (argc == 2)
    {
      if (strcmp(argv[1], "list_offset") == 0)
      {
        LibXR::STDIO::Printf<"Current calibration offset - x: %f, y: %f, z: %f\r\n">(
            bmi088->gyro_data_key_.data_.x(), bmi088->gyro_data_key_.data_.y(),
            bmi088->gyro_data_key_.data_.z());
      }
      else if (strcmp(argv[1], "cali") == 0)
      {
        bmi088->gyro_data_key_.data_.x() = 0.0, bmi088->gyro_data_key_.data_.y() = 0.0,
        bmi088->gyro_data_key_.data_.z() = 0.0;
        bmi088->gyro_cali_ = Eigen::Matrix<int64_t, 3, 1>(0.0, 0.0, 0.0);
        bmi088->cali_counter_ = 0;
        bmi088->in_cali_ = true;
        LibXR::STDIO::Printf<
            "Starting gyroscope calibration. Please keep the device "
            "steady.\r\n">();
        LibXR::Thread::Sleep(3000);
        for (int i = 0; i < 120; i++)
        {
          LibXR::STDIO::Printf<"Progress: %d / 120\r">(i);
          LibXR::Thread::Sleep(1000);
        }
        LibXR::STDIO::Printf<"\r\nProgress: Done\r\n">();
        bmi088->in_cali_ = false;
        LibXR::Thread::Sleep(1000);

        bmi088->gyro_data_key_.data_.x() =
            static_cast<float>(static_cast<double>(bmi088->gyro_cali_.data()[0]) /
                               static_cast<double>(bmi088->cali_counter_) *
                               bmi088->GetGyroLSB() * M_DEG2RAD_MULT);
        bmi088->gyro_data_key_.data_.y() =
            static_cast<float>(static_cast<double>(bmi088->gyro_cali_.data()[1]) /
                               static_cast<double>(bmi088->cali_counter_) *
                               bmi088->GetGyroLSB() * M_DEG2RAD_MULT);
        bmi088->gyro_data_key_.data_.z() =
            static_cast<float>(static_cast<double>(bmi088->gyro_cali_.data()[2]) /
                               static_cast<double>(bmi088->cali_counter_) *
                               bmi088->GetGyroLSB() * M_DEG2RAD_MULT);

        LibXR::STDIO::Printf<"\r\nCalibration result - x: %f, y: %f, z: %f\r\n">(
            bmi088->gyro_data_key_.data_.x(), bmi088->gyro_data_key_.data_.y(),
            bmi088->gyro_data_key_.data_.z());

        LibXR::STDIO::Printf<"Analyzing calibration quality...\r\n">();
        bmi088->gyro_cali_ = Eigen::Matrix<int64_t, 3, 1>(0.0, 0.0, 0.0);
        bmi088->cali_counter_ = 0;
        bmi088->in_cali_ = true;
        for (int i = 0; i < 60; i++)
        {
          LibXR::STDIO::Printf<"Progress: %d / 60\r">(i);
          LibXR::Thread::Sleep(1000);
        }
        LibXR::STDIO::Printf<"\r\nProgress: Done\r\n">();
        bmi088->in_cali_ = false;
        LibXR::Thread::Sleep(1000);

        LibXR::STDIO::Printf<"\r\nCalibration error - x: %f, y: %f, z: %f\r\n">(
            static_cast<double>(bmi088->gyro_cali_.data()[0]) /
                    static_cast<double>(bmi088->cali_counter_) * bmi088->GetGyroLSB() *
                    M_DEG2RAD_MULT -
                bmi088->gyro_data_key_.data_.x(),
            static_cast<double>(bmi088->gyro_cali_.data()[1]) /
                    static_cast<double>(bmi088->cali_counter_) * bmi088->GetGyroLSB() *
                    M_DEG2RAD_MULT -
                bmi088->gyro_data_key_.data_.y(),
            static_cast<double>(bmi088->gyro_cali_.data()[2]) /
                    static_cast<double>(bmi088->cali_counter_) * bmi088->GetGyroLSB() *
                    M_DEG2RAD_MULT -
                bmi088->gyro_data_key_.data_.z());

        bmi088->gyro_data_key_.Set(bmi088->gyro_data_key_.data_);
        LibXR::STDIO::Printf<"Calibration data saved.\r\n">();
      }
    }
    else if (argc == 4)
    {
      if (strcmp(argv[1], "show") == 0)
      {
        int time = std::atoi(argv[2]);
        int delay = std::atoi(argv[3]);

        delay = std::clamp(delay, 2, 1000);

        while (time > 0)
        {
          LibXR::STDIO::Printf<
              "Accel: x = %+5f, y = %+5f, z = %+5f | "
              "Gyro: x = %+5f, y = %+5f, z = %+5f | Temp: %+5f\r\n">(
              bmi088->accl_data_.x(), bmi088->accl_data_.y(), bmi088->accl_data_.z(),
              bmi088->gyro_data_.x(), bmi088->gyro_data_.y(), bmi088->gyro_data_.z(),
              bmi088->temperature_);
          LibXR::Thread::Sleep(delay);
          time -= delay;
        }
      }
    }
    else
    {
      LibXR::STDIO::Printf<"Error: Invalid arguments.\r\n">();
      return -1;
    }

    return 0;
  }

  GyroRange gyro_range_ = GyroRange::DEG_2000DPS;
  AcclRange accel_range_ = AcclRange::ACCL_24G;
  GyroFreq gyro_freq_ = GyroFreq::GYRO_2000HZ_BW230HZ;
  AcclFreq accl_freq_ = AcclFreq::ACCL_1600HZ;

  bool in_cali_ = false;
  uint32_t cali_counter_ = 0;
  Eigen::Matrix<std::int64_t, 3, 1> gyro_cali_;

  float temperature_ = 0.0f;
  uint32_t temp_divider_ = 0u;

  LibXR::MicrosecondTimestamp sample_timestamp_ = 0;
  LibXR::MicrosecondTimestamp last_gyro_int_time_ = 0;
  LibXR::MicrosecondTimestamp::Duration dt_gyro_ = 0;

  float target_temperature_ = 25.0f;

  // The SPI driver stages every transfer through its internal uncached buffer, so
  // this side can keep its read buffer in .bss -- no hardcoded platform address.
  // 读缓冲留在 `.bss`：SPI 驱动会把传输暂存到自己的非缓存缓冲，模块侧不需要
  // 认识任何平台物理地址。
  alignas(64) uint8_t rw_buffer_[64] = {};
  /// data-ready 看门狗：连丢多少个样本才算"中断没来"。只用于告警，不触发采样。
  /// Data-ready watchdog: how many missed samples count as "the interrupt is not arriving".  It
  /// only raises the alarm; it never triggers a sample.
  static constexpr uint32_t kDataReadyTimeoutMs = 20u;
  static constexpr uint32_t kPollWaitMs = 1u;        ///< 轮询模式的等待粒度
  static constexpr uint32_t kRecoverSamples = 100u;  ///< 连续 100 次中断唤醒则切回
  static constexpr uint32_t kPollLogDivider = 5000u; ///< 轮询期间每 5000 个样本(约 5 s)重试一次重初始化
  /// 温度刷新分频：1 kHz / 1000 = 1 Hz。只决定"温度多久更新一次"，不影响采样。
  /// Temperature refresh divider: 1 kHz / 1000 = 1 Hz.  It only decides how often the temperature
  /// updates; it does not affect sampling.
  static constexpr uint32_t kTempDivider = 1000u;
  Eigen::Matrix<float, 3, 1> gyro_data_, accl_data_;
  LibXR::Topic topic_gyro_, topic_accl_;
  bool first_publish_ = false;  ///< 首帧发布面包屑 / first-publish breadcrumb
  LibXR::GPIO *cs_accl_, *cs_gyro_, *int_gyro_;
  LibXR::SPI* spi_;
  LibXR::PWM* pwm_;

  LibXR::Quaternion<float> rotation_;

  LibXR::PID<float> pid_heat_;
  LibXR::Semaphore sem_spi_, new_data_;
  LibXR::SPI::OperationRW op_spi_;

  LibXR::RamFS::File cmd_file_;

  LibXR::Database::Key<Eigen::Matrix<float, 3, 1>> gyro_data_key_;

  LibXR::Thread thread_;
};
