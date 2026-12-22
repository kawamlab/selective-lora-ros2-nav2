"""UART adapter for FLINT/E220 normal mode. Does not write module registers."""
from packet_codec import make_packet, Parser


def open_serial(port, baud):
    import serial  # hardware-only dependency; simulations use a fake port
    return serial.Serial(port=port, baudrate=baud, bytesize=serial.EIGHTBITS,
                         parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
                         timeout=0, write_timeout=1.0,
                         xonxoff=False, rtscts=False, dsrdtr=False)
