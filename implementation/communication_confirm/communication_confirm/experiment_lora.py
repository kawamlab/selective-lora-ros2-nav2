"""Observe legacy CRLF read behavior without changing framing or timeout."""
from .submodules.lora import LoRa

class TraceLoRa(LoRa):
    def __init__(self,trace):
        super().__init__()
        self.trace=trace
    def read_all_int(self):
        buffer=getattr(self,'_recv_buffer',b'')
        count=self.s.in_waiting or 1
        self.trace.emit('uart_read_begin',requested=count,buffer_before=len(buffer))
        raw=self.s.read(count)
        self.trace.emit('uart_read_end',raw_hex=raw.hex(),size=len(raw))
        buffer+=raw
        if b'\r\n' in buffer:
            frame,rest=buffer.split(b'\r\n',1)
            self._recv_buffer=rest
            self.trace.emit('frame_extracted',frame_hex=frame.hex(),size=len(frame),buffer_remaining=len(rest))
            return frame
        self._recv_buffer=buffer
        return None
    def write(self,msg):
        self.trace.emit('uart_write_begin',frame_hex=msg.hex(),size=len(msg),internal_crlf=msg[:-2].count(b'\r\n'))
        try:
            n=self.s.write(msg)
        except Exception as e:
            self.trace.emit('uart_write_error',error=repr(e));raise
        self.trace.emit('uart_write_end',size=len(msg),written=n)
        # Same legacy public return behavior (None).
