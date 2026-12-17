#ifndef CUBEMARS_HARDWARE__CAN_COMMANDS_HPP_
#define CUBEMARS_HARDWARE__CAN_COMMANDS_HPP_

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>

#include "univan_control_msgs/utils/msg/motor_command.hpp"

namespace cubemars_hardware
{
    // ---------------------------------------------------------------------------
    // CAN payload constants
    // ---------------------------------------------------------------------------
    static inline constexpr std::uint8_t ZEROCMD[4] = {0, 0, 0, 0};

    static inline constexpr std::uint8_t MOTORENABLECMD[8] =
        {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};

    static inline constexpr std::uint8_t MOTORDISABLECMD[8] =
        {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};

    // NOTE: This is the MIT-mode "set zero position" payload. CubeMars servo-mode
    // firmware may instead accept a 1-byte payload {0|1|2} on control mode 5
    // (SET_ORIGIN_MODE). Verify against the firmware revision deployed on your
    // motors. If the servo-mode form is required, replace this constant and
    // adjust the length in the write_message() call sites.
    static inline constexpr std::uint8_t SETZEROPOSCMD[8] =
        {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE};
    // CubeMars AK servo-mode "set origin" payloads. Control mode 5
    // (SET_ORIGIN_MODE) takes a single byte:
    //   0x00 -- temporary zero (lost on power cycle); preferred for
    //           calibrate-on-startup workflows since it avoids wearing the
    //           motor's NVM.
    //   0x01 -- permanent zero (written to NVM; finite write endurance).
    //   0x02 -- restore the factory zero, discarding any prior set_origin.
    static inline constexpr std::uint8_t SET_ORIGIN_TEMPORARY[1] = {0x00};
    static inline constexpr std::uint8_t SET_ORIGIN_PERMANENT[1] = {0x01};
    static inline constexpr std::uint8_t SET_ORIGIN_RESTORE[1]   = {0x02};

    // ---------------------------------------------------------------------------
    // Joint kinematic limits (set from URDF)
    // ---------------------------------------------------------------------------
    /// @brief Per-joint mechanical range. Units match `use_meters_` (m or rad).
    struct JointLimits
    {
        double range{0.0};
        /// Highest position allowed once calibrated: see effective_top_limit().
        double top{0.0};
    };

    /// @brief Top limit after calibration: the smaller of the stroke @p range
    /// and the configured @p max_position. A missing (non-positive or not
    /// finite) @p max_position leaves the full @p range.
    inline double effective_top_limit(double range, double max_position)
    {
        if (std::isfinite(max_position) && max_position > 0.0) {
            return std::min(range, max_position);
        }
        return range;
    }

    // ---------------------------------------------------------------------------
    // Calibration phases
    // ---------------------------------------------------------------------------
    /// @brief Five-step calibration flow. See system.cpp::write() for the
    /// state transition diagram.
    ///
    ///   FIND_ROOT       -- drive in mount direction toward hard stop; detect
    ///                      via GPIO limit sensor, torque spike, or timeout.
    ///   SET_BOTTOM_ZERO -- issue SETZEROPOSCMD at the hard stop.
    ///   FIND_MIDSECTION -- move encoder to +/- range/2 (raw frame, no offset).
    ///   SET_MID_ZERO    -- issue SETZEROPOSCMD at midpoint; compute enc_offs_
    ///                      so that the reported position at the bottom == 0.
    ///   RETURN_TO_HOME  -- drive back to the bottom (now operational zero).
    ///   DONE            -- mark joint calibrated; calibration finished.
    ///   FAILED          -- terminal failure state; joint remains uncalibrated.
    ///
    /// Lowering (lift_controller OPERATION_LOWER) reuses this state machine
    /// without touching the calibration:
    ///   LOWERING        -- drive to position 0 (calibrated), or step down
    ///                      until the bottom is detected (uncalibrated).
    ///   LOWERED         -- lowering finished at the bottom.
    enum struct CalibrationPhase : std::uint8_t
    {
        FIND_ROOT = 1,
        SET_BOTTOM_ZERO = 2,
        FIND_MIDSECTION = 3,
        SET_MID_ZERO = 4,
        RETURN_TO_HOME = 5,
        DONE = 6,
        FAILED = 7,
        SET_RETRY_ZERO = 8,
        LOWERING = 9,
        LOWERED = 10,
        DEFAULT = 0  // not running
    };

    inline const char * to_string(CalibrationPhase p)
    {
        switch (p) {
            case CalibrationPhase::FIND_ROOT: return "FIND_ROOT";
            case CalibrationPhase::SET_BOTTOM_ZERO: return "SET_BOTTOM_ZERO";
            case CalibrationPhase::FIND_MIDSECTION: return "FIND_MIDSECTION";
            case CalibrationPhase::SET_MID_ZERO: return "SET_MID_ZERO";
            case CalibrationPhase::RETURN_TO_HOME: return "RETURN_TO_HOME";
            case CalibrationPhase::SET_RETRY_ZERO: return "SET_RETRY_ZERO";
            case CalibrationPhase::DONE: return "DONE";
            case CalibrationPhase::FAILED: return "FAILED";
            case CalibrationPhase::LOWERING: return "LOWERING";
            case CalibrationPhase::LOWERED: return "LOWERED";
            case CalibrationPhase::DEFAULT: return "DEFAULT";
        }
        return "UNKNOWN";
    }

    // ---------------------------------------------------------------------------
    // Hardware-wide lift power state
    // ---------------------------------------------------------------------------
    /// @brief Top-level state of the lift power. Distinct from per-joint
    /// calibration state. Transitions are driven from read() based on GPIO
    /// power-state input and telemetry timeout.
    enum struct LiftPowerState : std::uint8_t
    {
        ONLINE = 0,      // power on, telemetry flowing, normal operation
        OFFLINE = 1,     // power confirmed off via GPIO or telemetry timeout
        RECOVERING = 2,  // telemetry just resumed; awaiting (re)calibration
    };

    inline const char * to_string(LiftPowerState s)
    {
        switch (s) {
            case LiftPowerState::ONLINE:     return "ONLINE";
            case LiftPowerState::OFFLINE:    return "OFFLINE";
            case LiftPowerState::RECOVERING: return "RECOVERING";
        }
        return "UNKNOWN";
    }

    // ---------------------------------------------------------------------------
    // Hardware-wide Function Block state
    // ---------------------------------------------------------------------------
    /// @brief Top-level FB states
    enum struct FunctionBlockState : std::uint8_t
    {
        RUN = 1,    // sensor is engaged/ active
        STOP = 2,   // FB is stopped
        SAFE = 3,   // sensor is NOT engaged/ active
        ERROR = 4,  // FB is in error
        RESET = 5
    };

    // ---------------------------------------------------------------------------
    // Per-joint static calibration configuration (parsed from URDF on init)
    // ---------------------------------------------------------------------------
    /// @brief Static, joint-specific calibration tuning loaded from URDF.
    /// All position-like values are in the joint's reported units (m or rad,
    /// per the global `use_meters_` flag).
    /// @brief Where a midpoint calibration finishes (`calibration_return`).
    enum class CalibrationReturn
    {
        ZERO,    ///< Reported position 0 (the bottom).
        STORED,  ///< The last stored lift position, if usable; else 0.
    };

    /// @brief Parse the `calibration_return` joint parameter: "zero" or
    /// "stored". Returns false, leaving @p out unchanged, for any other value.
    inline bool parse_calibration_return(const std::string & s, CalibrationReturn & out)
    {
        if (s == "zero") { out = CalibrationReturn::ZERO; return true; }
        if (s == "stored") { out = CalibrationReturn::STORED; return true; }
        return false;
    }

    struct CalibrationConfig
    {
        /// Step issued each cycle while searching for the hard stop.
        /// Default chosen to be safe at typical control rates; tune per joint.
        double search_step{0.01};

        /// Minimum interval between successive position steps during FIND_ROOT.
        /// Decouples the search rate from the controller update rate so the
        /// motor's inner loop has time to track each setpoint.
        std::chrono::milliseconds step_period{20};

        /// Position tolerance for "arrived at target" checks (FIND_MIDSECTION,
        /// RETURN_TO_HOME).
        double position_tolerance{0.005};

        /// Torque-based stall detection threshold during FIND_ROOT only.
        /// Intentionally separate from the operational `trq_limit` because
        /// stall detection during calibration usually wants a more sensitive
        /// threshold. Set <= 0 to disable torque detection.
        double stall_torque{0.0};

        /// How long the joint must stay within position_tolerance of its target,
        /// and nearly still, before an arrival counts (see settled_at()).
        std::chrono::milliseconds settle{100};

        /// Distance (reported units) by which the calibrated 0 lies below the
        /// bottom origin, i.e. below where the limit sensor activated, so the
        /// sensor is solidly active at 0 rather than on its edge. The joint must
        /// have at least this much travel below the sensor edge.
        double bottom_margin{0.0005};

        /// Calibrated lowering: when the lift settles at 0 without the bottom
        /// sensor, step down by lower_seek_step per step_period, at most
        /// lower_seek_distance below 0, until the sensor activates.
        /// lower_seek_distance 0 disables the search.
        double lower_seek_step{0.0002};
        double lower_seek_distance{0.003};

        /// Per-phase timeout. If a single phase does not progress within this
        /// duration the joint is marked FAILED.
        std::chrono::seconds phase_timeout{10};

        /// Settling delay after issuing SETZEROPOSCMD before the new zero is
        /// trusted in subsequent reads. Empirically 5-50 ms on CubeMars.
        std::chrono::milliseconds zero_settle{20};

        /// Where a midpoint calibration finishes (`calibration_return`).
        CalibrationReturn return_to{CalibrationReturn::ZERO};

        /// Whether this joint participates in calibration at all. Joints that
        /// have `bypass_calibration` set are pre-marked calibrated and skip
        /// the flow entirely.
        bool enabled{true};

        /// Name of the GPIO interface group providing the limit-sensor readings
        /// for this joint inside the gpio_state_msg interface group. Empty
        /// means no per-joint sensor.
        std::string gpio_sensor_group_name{};
        
        /// Name of the GPIO interface name for upper-limit-sensor.
        /// Empty means no per-joint sensor.
        std::string gpio_top_sensor_ifc_name{};

        /// Name of the GPIO interface name for lower-limit-sensor.
        /// Empty means no per-joint sensor.
        std::string gpio_bottom_sensor_ifc_name{};
    };

    // ---------------------------------------------------------------------------
    // Per-joint dynamic calibration runtime state
    // ---------------------------------------------------------------------------
    /// @brief Mutable per-joint state tracked during an active calibration run.
    /// Reset on every calibration entry.
    struct CalibrationRuntime
    {
        CalibrationPhase phase{CalibrationPhase::DEFAULT};
        std::chrono::steady_clock::time_point phase_started{};
        std::chrono::steady_clock::time_point last_step{};
        std::chrono::steady_clock::time_point zero_issued{};
        bool zero_cmd_pending{false};   // waiting for zero_settle to elapse
        bool limit_sensor_seen{false};  // latched once per phase
        double commanded_setpoint{0.0}; // raw-frame setpoint being driven to
        std::chrono::steady_clock::time_point mode_wait_started{}; // epoch = not waiting for position mode
        std::uint16_t retry_count{0};   // out-of-range retries used this run
        // Since when the joint has been settled at its target; epoch = not settled.
        std::chrono::steady_clock::time_point settle_since{};
        // Raw positions (enc_offs_ == 0) where FIND_ROOT detected the limit sensor
        // and where SET_BOTTOM_ZERO set the origin; NaN when unknown. The lift
        // coasts between the two, so the sensor edge lies edge_above above the
        // origin (reported units, up positive; 0 when unknown).
        double edge_raw{std::numeric_limits<double>::quiet_NaN()};
        double origin_raw{std::numeric_limits<double>::quiet_NaN()};
        double edge_above{0.0};
        // Raw position of the midpoint origin in the bottom-origin frame, measured
        // when SET_MID_ZERO zeroes there; NaN until then.
        double mid_raw{std::numeric_limits<double>::quiet_NaN()};
        // Where this run finishes (reported frame); NaN until SET_MID_ZERO picks it.
        double target_position{std::numeric_limits<double>::quiet_NaN()};
        // This run lowers the lift instead of calibrating it.
        bool lowering{false};
        // Lowering a calibrated lift: drive to reported 0 rather than search.
        bool lower_to_zero{false};
        // Calibrated lowering: the bottom sensor was active when it began, so no
        // activation edge can be seen to re-reference the zero.
        bool sensor_at_start{false};
        // Calibrated lowering: the zero was re-referenced (once per lowering).
        bool rereferenced{false};
        // Calibrated lowering: searching below 0 for the sensor, at seek_setpoint
        // (reported frame); seek_failed once the search gave up.
        bool seeking{false};
        bool seek_failed{false};
        double seek_setpoint{0.0};
        // Search start (offset frame) of an uncalibrated lowering, to bound its travel.
        double lower_start{0.0};
        // After a calibration or lowering ends, ignore the controller's position
        // command until it changes from held_command (its value when the hold
        // began) or matches hold_target (where the lift was left).
        bool hold{false};
        double held_command{std::numeric_limits<double>::quiet_NaN()};
        double hold_target{std::numeric_limits<double>::quiet_NaN()};
    };

    // ---------------------------------------------------------------------------
    // Lower-limit sensor decision helpers (pure, unit-testable)
    // ---------------------------------------------------------------------------

    /// @brief Debounce state of one lower-limit sensor.
    struct LimitDebounce
    {
        int active{0};    // consecutive active readings
        int inactive{0};  // consecutive inactive readings
        bool asserted{false};
    };

    /// @brief Debounced lower-limit sensor. Updates @p d and returns whether
    /// the limit is asserted: activation requires @p assert_frames consecutive
    /// active readings, release @p release_frames consecutive inactive ones, so
    /// a sensor sitting on its edge does not chatter. Holding the limit a few
    /// frames longer is safe: it only blocks motion toward the limit.
    inline bool limit_debounce_update(
        LimitDebounce & d, int assert_frames, int release_frames, bool active_reading)
    {
        if (active_reading) {
            d.inactive = 0;
            if (d.active < assert_frames) ++d.active;
            if (d.active >= assert_frames) d.asserted = true;
        } else {
            d.active = 0;
            if (d.inactive < release_frames) ++d.inactive;
            if (d.inactive >= release_frames) d.asserted = false;
        }
        return d.asserted;
    }

    /// @brief Position floor while at the lower limit, latched where the limit
    /// was first asserted so it does not follow the lift down. @p latched (NaN
    /// = none) is updated in place; returns it.
    inline double latch_limit_floor(double & latched, bool at_limit, double pos)
    {
        if (!at_limit) {
            latched = std::numeric_limits<double>::quiet_NaN();
        } else if (std::isnan(latched)) {
            latched = pos;
        }
        return latched;
    }

    /// @brief While at the lower limit, forbid commanding a position below the
    /// current position (downward). A NaN current position leaves @p cmd as-is.
    inline double clamp_position_at_lower_limit(double cmd, double current_pos, bool at_limit)
    {
        if (at_limit && !std::isnan(current_pos) && cmd < current_pos) return current_pos;
        return cmd;
    }

    /// @brief While at the lower limit, block a negative (downward) command
    /// (velocity or effort); away-from-limit commands pass unchanged.
    inline double clamp_downward_at_lower_limit(double cmd, bool at_limit)
    {
        if (at_limit && cmd < 0.0) return 0.0;
        return cmd;
    }

    /// @brief Floor for a position command while at the lower limit: the
    /// position @p pos (current or latched). A calibrated joint may still travel
    /// down to its 0, which lies below the sensor edge (see
    /// CalibrationConfig::bottom_margin); its command is floored at 0 elsewhere.
    inline double lower_limit_floor(double pos, bool calibrated)
    {
        return calibrated ? std::min(pos, 0.0) : pos;
    }

    /// @brief Height of the limit sensor's activation edge above the bottom
    /// origin (reported units, up positive), from raw positions taken before the
    /// origin was set: @p edge_raw where the sensor was detected, @p origin_raw
    /// where the origin was set. 0 when either is unknown; clamped to [0, @p max]
    /// so a bad reading cannot move the zero far.
    inline double sensor_edge_above_origin(
        double edge_raw, double origin_raw, double dir_up, double max)
    {
        if (!std::isfinite(edge_raw) || !std::isfinite(origin_raw)) return 0.0;
        return std::clamp((edge_raw - origin_raw) * dir_up, 0.0, std::max(0.0, max));
    }

    /// @brief Encoder offset after calibration (raw output units). The bottom
    /// origin (raw 0 when it was set) is where the limit sensor activated;
    /// @p mid_raw is the raw position, in that frame, where the encoder was
    /// re-zeroed afterwards (0 when it was not). The result puts reported 0
    /// @p margin below the bottom origin:
    ///   reported = (raw - offset) * dir_up, raw at bottom origin = -mid_raw.
    inline double calibration_offset(double mid_raw, double dir_up, double margin)
    {
        return -mid_raw - dir_up * margin;
    }

    /// @brief Correction (reported units) that re-references the zero so the
    /// bottom sensor's activation edge, seen at @p edge_pos, reads @p margin
    /// (see CalibrationConfig::bottom_margin). NaN when @p edge_pos is unknown or
    /// the correction exceeds @p max_correction (a sensor or encoder fault, not
    /// drift: keep the calibration). Apply as enc_offs_ += dir_up * correction.
    inline double sensor_rereference(double edge_pos, double margin, double max_correction)
    {
        if (!std::isfinite(edge_pos)) return std::numeric_limits<double>::quiet_NaN();
        const double correction = edge_pos - margin;
        return std::abs(correction) <= max_correction
          ? correction : std::numeric_limits<double>::quiet_NaN();
    }

    /// @brief Next setpoint of the search below 0 for the bottom sensor:
    /// @p setpoint lowered by @p step, or NaN once that would pass -@p distance.
    inline double next_seek_setpoint(double setpoint, double step, double distance)
    {
        const double next = setpoint - step;
        return next < -distance - 1e-12 ? std::numeric_limits<double>::quiet_NaN() : next;
    }

    /// @brief Once calibrated, cap a position command at the top limit @p top.
    /// Uncalibrated joints, or no top limit (non-positive), pass unchanged.
    inline double clamp_position_to_top(double cmd, double top, bool calibrated)
    {
        if (calibrated && top > 0.0 && cmd > top) return top;
        return cmd;
    }

    /// @brief Where calibration finishes after SET_MID_ZERO (reported frame):
    /// the stored position when it is finite and within [0, top], else the
    /// bottom (0). @p top is the joint's top limit (see effective_top_limit()).
    inline double calibration_return_target(double stored, double top)
    {
        if (std::isfinite(stored) && stored >= 0.0 && stored <= top) return stored;
        return 0.0;
    }

    /// @brief Where a midpoint calibration finishes for @p mode: 0 for ZERO,
    /// calibration_return_target(@p stored, @p top) for STORED.
    inline double calibration_return_target(CalibrationReturn mode, double stored, double top)
    {
        return mode == CalibrationReturn::STORED ? calibration_return_target(stored, top) : 0.0;
    }

    /// @brief Whether a joint has arrived at @p target and stopped: |@p pos -
    /// @p target| < @p tol and |@p vel| <= @p tol per second, held continuously
    /// for @p settle. @p since tracks when that began (epoch = not settled) and
    /// is reset whenever the condition breaks. A NaN position never settles.
    inline bool settled_at(
        double pos, double vel, double target, double tol,
        std::chrono::steady_clock::time_point now,
        std::chrono::steady_clock::time_point & since, std::chrono::milliseconds settle)
    {
        const bool inside = std::isfinite(pos) && std::abs(pos - target) < tol &&
                            std::isfinite(vel) && std::abs(vel) <= tol;
        if (!inside) {
            since = {};
            return false;
        }
        if (since.time_since_epoch().count() == 0) since = now;
        return now - since >= settle;
    }

    /// @brief What write() does with the controller's position command while a
    /// hold is active (after a calibration or lowering).
    enum struct HoldAction : std::uint8_t
    {
        KEEP,     // send nothing; the motor keeps the target it was given
        SNAP,     // send the hold target instead of the command; the hold continues
        RELEASE,  // end the hold and follow the command
    };

    /// @brief Decide the hold action for @p command. A command within
    /// @p tolerance of @p hold_target (where the lift was left) is treated as
    /// that target, so a near-miss re-seed (e.g. the position read while the
    /// lift was still settling) cannot park the lift short of it. A NaN command
    /// (none) or the unchanged @p held_command (its value when the hold began,
    /// NaN meaning none) keeps the hold; any other command releases it.
    /// A SNAP clears @p held_command: the controller has moved on from its stale
    /// command, so a later command equal to it (e.g. 0 after a calibration that
    /// began from 0) is a real request and must release the hold.
    inline HoldAction command_hold_action(
        double command, double & held_command, double hold_target, double tolerance)
    {
        if (std::isnan(command)) return HoldAction::KEEP;
        if (std::isfinite(hold_target) && std::abs(command - hold_target) < tolerance) {
            held_command = std::numeric_limits<double>::quiet_NaN();
            return HoldAction::SNAP;
        }
        if (!std::isnan(held_command) && command == held_command) return HoldAction::KEEP;
        return HoldAction::RELEASE;
    }

    /// @brief Return true if Function Block is in RUN state else FALSE
    inline bool check_fb_enabled(std::uint8_t state)
    {
        return (state == static_cast<std::uint8_t>(FunctionBlockState::RUN));
    }

    // ---------------------------------------------------------------------------
    // Motion direction helpers (pure, unit-testable)
    // ---------------------------------------------------------------------------

    /// @brief Generated helpers of MotorCommand::motion_direction.
    namespace motion_direction = univan::control::msgs::msg::motor_command::motion_direction;

    /// @brief Direction a joint moves in, as MotorCommand::motion_direction.
    using MotionDirection = motion_direction::Enum;

    /// @brief Direction of a single velocity reading. @p up_speed is the joint
    /// velocity in the reported frame (positive moves up). Faster than
    /// @p threshold up is UP, faster than @p threshold down is DOWN; anything
    /// else, NaN included, is STOPPED.
    inline MotionDirection direction_from_speed(double up_speed, double threshold)
    {
        if (up_speed > threshold) return MotionDirection::DIRECTION_UP;
        if (up_speed < -threshold) return MotionDirection::DIRECTION_DOWN;
        return MotionDirection::DIRECTION_STOPPED;
    }

    /// @brief Debounce state of the reported motion direction of one joint.
    struct MotionDirectionFilter
    {
        /// Direction currently reported.
        MotionDirection reported{MotionDirection::DIRECTION_STOPPED};
        /// Direction the readings have switched to, not reported yet.
        MotionDirection candidate{MotionDirection::DIRECTION_STOPPED};
        /// Consecutive readings of @c candidate.
        int count{0};
    };

    /// @brief Debounced motion direction. The reported direction changes only
    /// after @p frames consecutive readings of the same new direction, so a
    /// single noisy velocity reading neither starts nor ends a motion. Updates
    /// @p filter in place and returns the reported direction.
    inline MotionDirection motion_direction_update(
        MotionDirectionFilter & filter, int frames, MotionDirection reading)
    {
        if (reading == filter.reported) {
            filter.count = 0;
            return filter.reported;
        }
        if (reading != filter.candidate) {
            filter.candidate = reading;
            filter.count = 0;
        }
        if (++filter.count >= frames) {
            filter.reported = reading;
            filter.count = 0;
        }
        return filter.reported;
    }
}

#endif  // CUBEMARS_HARDWARE__CAN_COMMANDS_HPP_