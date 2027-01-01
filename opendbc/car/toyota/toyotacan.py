import copy
import math

from opendbc.car import CanData
from opendbc.car.crc import CRC16_XMODEM
from opendbc.car.structs import CarParams

SteerControlType = CarParams.SteerControlType


def create_steer_command(packer, steer, steer_req):
  """Creates a CAN message for the Toyota Steer Command."""

  values = {
    "STEER_REQUEST": steer_req,
    "STEER_TORQUE_CMD": steer,
    "SET_ME_1": 1,
  }
  return packer.make_can_msg("STEERING_LKA", 0, values)


def create_lta_steer_command(packer, steer_control_type, steer_angle, steer_req, frame, torque_wind_down):
  """Creates a CAN message for the Toyota LTA Steer Command."""

  values = {
    "COUNTER": frame + 128,
    "SETME_X1": 1,  # suspected LTA feature availability
    # 1 for TSS 2.5 cars, 3 for TSS 2.0. Send based on whether we're using LTA for lateral control
    "SETME_X3": 1 if steer_control_type == SteerControlType.angle else 3,
    "PERCENTAGE": 100,
    "TORQUE_WIND_DOWN": torque_wind_down,
    "ANGLE": 0,
    "STEER_ANGLE_CMD": steer_angle,
    "STEER_REQUEST": steer_req,
    "STEER_REQUEST_2": steer_req,
    "CLEAR_HOLD_STEERING_ALERT": 0,
  }
  return packer.make_can_msg("STEERING_LTA", 0, values)


def create_lta_steer_command_2(packer, frame):
  values = {
    "COUNTER": frame + 128,
  }
  return packer.make_can_msg("STEERING_LTA_2", 0, values)


def create_accel_command(packer, accel, pcm_cancel, permit_braking, standstill_req, lead, acc_type, fcw_alert, distance):
  # TODO: find the exact canceling bit that does not create a chime
  values = {
    "ACCEL_CMD": accel,
    "ACC_TYPE": acc_type,
    "DISTANCE": distance,
    "MINI_CAR": lead,
    "PERMIT_BRAKING": permit_braking,
    "RELEASE_STANDSTILL": not standstill_req,
    "CANCEL_REQ": pcm_cancel,
    "ALLOW_LONG_PRESS": 1,
    "ACC_CUT_IN": fcw_alert,  # only shown when ACC enabled
  }
  return packer.make_can_msg("ACC_CONTROL", 0, values)


def create_accel_command_2(packer, accel):
  values = {
    "ACCEL_CMD": accel,
  }
  return packer.make_can_msg("ACC_CONTROL_2", 0, values)


def create_tss3_brake_cancel_command(packer, stock_brake, bus):
  """Clone live 0x101 state and assert only the native brake-cancel bit."""
  values = {
    "SET_ME_1": 1,
    "BRAKE_PRESSED": 1,
    "BRAKE_BYTE_1": stock_brake.get("BRAKE_BYTE_1", 0),
    "BRAKE_BYTE_3": stock_brake.get("BRAKE_BYTE_3", 0),
  }
  return packer.make_can_msg("BRAKE_MODULE", bus, values)


def create_tss3_control_request(packer, bus: int, stock_request, lat_active: bool, angle: float, accel: float, set_speed_kph: float, frame: int):
  """CONTROL_REQUEST without the SecOC trailer, with stock longitudinal only the lateral request and sequence of the FRC's are replaced."""
  values = stock_request or {
    "CRUISE_OPERATING_LATCH": 1,
    "SET_ME_1": 1,
    "LONGITUDINAL_REQUEST_ID_UPPER": 11,
    "LONGITUDINAL_ALLOCATION_METHOD_UPPER": 1,  # engine and brake
    "LONGITUDINAL_REQUEST_ACCEL_UPPER": accel,
    "LONGITUDINAL_REQUEST_ACCEL_LOWER": accel,
    "SET_SPEED": min(max(round(set_speed_kph), 0), 255),
    "SET_ME_X7FFF": 0x7FFF,
    "SET_ME_X7FFF_2": 0x7FFF,
    "CRUISE_STATE_MIRROR": 1,  # native 0x40 policy; exact OEM meaning is unconfirmed
    "CRUISE_REQUEST_ACTIVE": 1,
  }
  return packer.make_can_msg("CONTROL_REQUEST", bus, values | {
    "LATERAL_REQUEST_PINION_ANGLE": math.radians(angle),
    "LATERAL_REQUEST_ID": 11 if lat_active else 0,  # LTA/LCA
    "LATERAL_ASSIST_GAIN": 1.0 if lat_active else 0.5,
    "LATERAL_DAMPING_GAIN": 0,
    "REQUEST_SEQUENCE": frame % 64,
  })


def create_tss3_cruise_display(bus: int, active: bool, initialized: bool, set_speed: int, distance: int) -> CanData:
  state = 0x10 if active else 0x08
  data = bytes((0xC0 if active else 0xA0, 0x10 if initialized else 0, set_speed, 0x90 if active else 0x48, 0x80,
                (distance << 5) | state, 0xA0, 0x80))
  return CanData(0x251, data, bus)


def create_tss3_lkas_hud(packer, bus, stock_hud, steer_alert: bool):
  values = copy.copy(stock_hud)

  # forward startup and unknown states untouched
  if values["LTA_MODE"] in (0x10, 0x12, 0x14) and values["LTA_INDICATOR"] in (0, 1, 2):
    # the meter always shows the FRC's own LTA state, filter the stock
    # hands-on warning and show openpilot's own instead
    values.update({
      "HANDS_ON_WARNING": 3 if steer_alert else 0,
      "HANDS_ON_WARNING_2": 0,
    })

  return packer.make_can_msg("LKAS_HUD", bus, values)


def create_pcs_commands(packer, accel, active, mass):
  values1 = {
    "COUNTER": 0,
    "FORCE": round(min(accel, 0) * mass * 2),
    "STATE": 3 if active else 0,
    "BRAKE_STATUS": 0,
    "PRECOLLISION_ACTIVE": 1 if active else 0,
  }
  msg1 = packer.make_can_msg("PRE_COLLISION", 0, values1)

  values2 = {
    "DSS1GDRV": min(accel, 0),     # accel
    "PCSALM": 1 if active else 0,  # goes high same time as PRECOLLISION_ACTIVE
    "IBTRGR": 1 if active else 0,  # unknown
    "PBATRGR": 1 if active else 0, # noisy actuation bit?
    "PREFILL": 1 if active else 0, # goes on and off before DSS1GDRV
    "AVSTRGR": 1 if active else 0,
  }
  msg2 = packer.make_can_msg("PRE_COLLISION_2", 0, values2)

  return [msg1, msg2]


def create_acc_cancel_command(packer):
  values = {
    "GAS_RELEASED": 0,
    "CRUISE_ACTIVE": 0,
    "ACC_BRAKING": 0,
    "ACCEL_NET": 0,
    "CRUISE_STATE": 0,
    "CANCEL_REQ": 1,
  }
  return packer.make_can_msg("PCM_CRUISE", 0, values)


def create_fcw_command(packer, fcw):
  values = {
    "PCS_INDICATOR": 1,  # PCS turned off
    "FCW": fcw,
    "SET_ME_X20": 0x20,
    "SET_ME_X10": 0x10,
    "PCS_OFF": 1,
    "PCS_SENSITIVITY": 0,
  }
  return packer.make_can_msg("PCS_HUD", 0, values)


def create_ui_command(packer, steer, chime, left_line, right_line, left_lane_depart, right_lane_depart, enabled, stock_lkas_hud):
  values = {
    "TWO_BEEPS": chime,
    "LDA_ALERT": steer,
    "RIGHT_LINE": 3 if right_lane_depart else 1 if right_line else 2,
    "LEFT_LINE": 3 if left_lane_depart else 1 if left_line else 2,
    "BARRIERS": 1 if enabled else 0,

    # static signals
    "SET_ME_X02": 2,
    "SET_ME_X01": 1,
    "LKAS_STATUS": 1,
    "REPEATED_BEEPS": 0,
    "LANE_SWAY_FLD": 7,
    "LANE_SWAY_BUZZER": 0,
    "LANE_SWAY_WARNING": 0,
    "LDA_FRONT_CAMERA_BLOCKED": 0,
    "TAKE_CONTROL": 0,
    "LANE_SWAY_SENSITIVITY": 2,
    "LANE_SWAY_TOGGLE": 1,
    "LDA_ON_MESSAGE": 0,
    "LDA_MESSAGES": 0,
    "LDA_SA_TOGGLE": 1,
    "LDA_SENSITIVITY": 2,
    "LDA_UNAVAILABLE": 0,
    "LDA_MALFUNCTION": 0,
    "LDA_UNAVAILABLE_QUIET": 0,
    "ADJUSTING_CAMERA": 0,
    "LDW_EXIST": 1,
  }

  # lane sway functionality
  # not all cars have LKAS_HUD — update with camera values if available
  if len(stock_lkas_hud):
    values.update({s: stock_lkas_hud[s] for s in [
      "LANE_SWAY_FLD",
      "LANE_SWAY_BUZZER",
      "LANE_SWAY_WARNING",
      "LANE_SWAY_SENSITIVITY",
      "LANE_SWAY_TOGGLE",
    ]})

  return packer.make_can_msg("LKAS_HUD", 0, values)


def toyota_checksum(address: int, sig, d: bytearray) -> int:
  # covers the frame up to the checksum byte, which isn't always the last one (TSS3 EPS_STATUS has it in byte 7 of 32)
  length = sig.msb // 8 + 1
  if len(d) < length:
    return -1
  s = length
  addr = address
  while addr:
    s += addr & 0xFF
    addr >>= 8
  for i in range(length - 1):
    s += d[i]
  return s & 0xFF


def toyota_e2e_checksum(address: int, sig, d: bytearray) -> int:
  # AUTOSAR E2E profile 5: CRC-16/CCITT over the payload after the checksum, then the address as the data ID
  crc = 0xFFFF
  for byte in (*d[2:], address & 0xFF, (address >> 8) & 0xFF):
    crc = ((crc << 8) ^ CRC16_XMODEM[((crc >> 8) ^ byte) & 0xFF]) & 0xFFFF
  return crc
