"""D3 v1 compact diagnostic protocol. Camera and MCU clocks are independent."""
import base64
import binascii
import struct

WORDS = 'capture_ms receive_ms camera_ms task_elapsed_ms tracking_samples firmware_dropped tracking_violations'.split()
SHORTS = 'camera_sequence ctrl_dt measurement_age_ms flags'.split()
VALUES = 'ball_pos ball_vel profile_velocity reference_position reference_velocity pid_raw pid_out angle target_angle p_out d_out ff_out bias_deg tracking_error tracking_max_error'.split()
SCALES = [1,1,10,100,10,100,100,100,100,100,100,100,100,100,100]
DIAG_FIELDS = WORDS + SHORTS + VALUES + ['vision_status','value_clipped','command_limited','saturated','angle_err']
WIRE = struct.Struct('<7I4H15hH')

def decode_diagnostic(line):
    if not line.startswith('D3,'):
        raise ValueError('Unknown diagnostic version')
    packet = base64.b64decode(line[3:], validate=True)
    if len(packet) != WIRE.size or binascii.crc_hqx(packet[:-2], 0xffff) != int.from_bytes(packet[-2:], 'little'):
        raise ValueError('Diagnostic length/CRC mismatch')
    values = WIRE.unpack(packet)
    result = dict(zip(WORDS+SHORTS, values[:11]))
    result.update((name, value/scale) for name,value,scale in zip(VALUES,values[11:-1],SCALES))
    flags = result['flags']
    result.update(vision_status=flags>>8, value_clipped=int(bool(flags&2)),
                  command_limited=int(bool(flags&4)), saturated=int(bool(flags&1)),
                  angle_err=(result['target_angle']-result['angle']+180)%360-180)
    return result
