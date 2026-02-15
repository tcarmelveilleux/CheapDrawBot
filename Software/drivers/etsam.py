import serial
import time

class EtsamDriver(object):
    FRAME_END = 0x7E
    FRAME_ESC = 0x7D
    FRAME_ESC_MASK = 0x20

    def __init__(self, serial_device, timeout=None, **kwargs):
        self._port = serial.Serial(serial_device, baudrate=115200, timeout=0.1)
        self._num_axes = 2
        self._timeout = timeout

    def close(self):
        self._port.close()

    def _escape(self, frame):
        frame = frame.replace(chr(self.FRAME_ESC),chr(self.FRAME_ESC) + chr(self.FRAME_ESC ^ self.FRAME_ESC_MASK))
        frame = frame.replace(chr(self.FRAME_END),chr(self.FRAME_ESC) + chr(self.FRAME_END ^ self.FRAME_ESC_MASK))
        return frame

    def _unescape(self, frame):
        frame = frame.replace(chr(self.FRAME_ESC) + chr(self.FRAME_END ^ self.FRAME_ESC_MASK), chr(self.FRAME_END))
        frame = frame.replace(chr(self.FRAME_ESC) + chr(self.FRAME_ESC ^ self.FRAME_ESC_MASK), chr(self.FRAME_ESC))
        return frame

    def _sendrecv(self, data, timeout=None):
        to_send = self._escape(data) + chr(self.FRAME_END)

        self._port.write(to_send)
        start_time = time.time()
        if timeout is not None:
            self._port.timeout = timeout / 10.0

        frame = []
        while (time.time() - start_time) < self._timeout:
            b = self._port.read(1)
            if len(b) == 0:
                continue

            if ord(b) == self.FRAME_END:
                received = self._unescape("".join(frame))
                print received
                return received
            else:
                frame.append(b)
        return None

    def home(self, axis_idx):
        if axis_idx >= self._num_axes:
            raise ValueError("Axis index invalid: %d" % axis_idx)
        resp = self._sendrecv("h,%d" % axis_idx)
        if resp != "h":
            raise IOError("Error executing command: %s" % resp)

    def set_target(self, axis_idx, target_counts):
        if axis_idx >= self._num_axes:
            raise ValueError("Axis index invalid: %d" % axis_idx)
        resp = self._sendrecv("t,%d,%d" % (axis_idx, target_counts))
        if resp != "t":
            raise IOError("Error executing command: %s" % resp)


def main():
    SERIAL_DEVICE = "COM6"
    robot = EtsamDriver(serial_device=SERIAL_DEVICE, timeout=1)
    #robot.home(0)
    #print "Homed 0"
    #robot.home(1)
    #print "Homed 1"

    robot.set_target(0, 1000)
    #print "Set 0"
    robot.set_target(1, 1000)
    #print "set 1"

    robot.close()

if __name__ == '__main__':
    main()