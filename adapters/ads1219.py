"""
ADS1219 24-bit ADC adapter
See https://www.ti.com/lit/ds/symlink/ads1219.pdf
"""

import time
import struct
import logging
from typing import Any

from .device import Device
from .i2c import I2CDevice

log = logging.getLogger('DEV')

class ADS1219Device(I2CDevice):
    """ADS1219 ADC adapter"""
    MODEL_NAME = 'ADS1219'
    I2C_ADDR   = 0x40
    NCHANNELS  = 2
    TOUT       = .5
    IDLE_DELAY = .05 # 20 sps

    # Reference voltage source
    VREF_INT = 0 # Internal 2.048V reference selected
    VREF_EXT = 1 # External reference selected using dedicated REFP and REFN inputs
    # Mux configuration values
    MUX_0_1 = 0 # AINP = AIN0, AINN = AIN1
    MUX_2_3 = 1 # AINP = AIN2, AINN = AIN3
    MUX_1_2 = 2 # AINP = AIN1, AINN = AIN2
    MUX_0_G = 3 # AINP = AIN0, AINN = AGND
    MUX_1_G = 4 # AINP = AIN1, AINN = AGND
    MUX_2_G = 5 # AINP = AIN2, AINN = AGND
    MUX_3_G = 6 # AINP = AIN3, AINN = AGND
    MUX_SHORT = MUX_MAX = 7 # AINP and AINN shorted to AVDD / 2
    # ADC configuration
    VREF = VREF_INT # 2.048V internal
    # The gain and mux for two possible readout channels
    GAIN = [1, 1]
    MUX  = [MUX_0_1, MUX_3_G]

    # Special modes
    OC = 0 # offset compensation
    OS = 0 # oversampling

    def set_gain(self, gain: int, chan: int = 0) -> bool:
        """Set gain for the given readout channel"""
        assert 0 <= chan < self.NCHANNELS
        if gain in (1, 4):
            self.GAIN = self.GAIN.copy()
            self.GAIN[chan] = gain
            return True
        return False

    def set_mux(self, mux: int, chan: int = 0) -> bool:
        """Set input MUX configuration for the given readout channel"""
        assert 0 <= chan < self.NCHANNELS
        if 0 <= mux <= self.MUX_MAX:
            self.MUX = self.MUX.copy()
            self.MUX[chan] = mux
            return True
        return False

    def set_vref(self, vref: int) -> bool:
        """Set reference voltage source"""
        if 0 <= vref < 2:
            self.VREF = vref
            return True
        return False

    def set_offset_compensation(self, en: int) -> bool:
        """Set offset compensation mode"""
        if 0 <= en <= 1:
            self.OC = en
            return True
        return False

    def set_oversampling(self, cnt: int) -> bool:
        """Set oversampling mode"""
        if cnt >= 0:
            self.OS = cnt
            return True
        return False

    def set_param(self, key: str, val: str|int|float) -> bool:
        """
        Set device specific parameter.
        Returns True if key / val pair is recognized, False otherwise.
        """
        lkey = key.lower()
        try:
            if lkey == 'gain':
                return self.set_gain(int(val), 0)
            if lkey == 'again':
                return self.set_gain(int(val), 1)
            if lkey == 'mux':
                return self.set_mux(int(val), 0)
            if lkey == 'amux':
                return self.set_mux(int(val), 1)
            if lkey == 'vref':
                return self.set_vref(int(val))
            if lkey == 'oc':
                return self.set_offset_compensation(int(val))
            if lkey == 'os':
                return self.set_oversampling(int(val))
        except Exception as e:
            log.debug(e, exc_info=True)
            return False
        return super().set_param(key, val)

    def _write(self, cmd: int, data: list[int] = []) -> bool:
        """Send command with optional data payload"""
        res = self.adapter.i2c_write(self.I2C_ADDR, [cmd] + data)
        if not res:
            log.error('ADS1219 command %x failed', cmd)
        return res

    def _read(self, cmd: int, nbytes: int) -> list[int]|None:
        """Send command and read nbytes of response"""
        resp = self.adapter.i2c_write_read(self.I2C_ADDR, [cmd], nbytes)
        if not resp:
            log.error('ADS1219 failed to read %d bytes by command %x', (nbytes, cmd))
        return resp

    def _reset(self) -> bool:
        """Reset chip"""
        return self._write(6)

    def _start(self) -> bool:
        """Start conversion"""
        return self._write(8)

    def _rreg(self, reg: int) -> list[int]|None:
        """Read 1 byte register at the given address"""
        return self._read(0x20 + (reg << 2), 1)

    def _wreg(self, val) -> bool:
        """Write configuration register"""
        return self._write(0x40, [val])

    def _rdata(self) -> list[int]|None:
        """Read 3 bytes of conversion data"""
        return self._read(0x10, 3)

    def _get_drdy(self) -> int|None:
        """Read data ready flag"""
        sta = self._rreg(1)
        if sta is None:
            return None
        return sta[0] >> 7

    def exec_conversion_raw(self, mux: int, gain: int, idle_sleep=time.sleep) -> bytes|None:
        """Executes single conversion given MUX and gain value. Returns raw bytes result or None on error."""
        if not self.is_connected():
            return None
        G = {1: 0, 4: 1}[gain]
        cfg = (mux << 5) + (G << 4) + self.VREF
        res = self._wreg(cfg) and self._start()
        if not res:
            log.error('ADS1219 failed to start conversion')
            return None
        wait = self.TOUT
        while True:
            delay = self.IDLE_DELAY
            idle_sleep(delay)
            drdy = self._get_drdy()
            if drdy is None:
                log.error('ADS1219 failed to query conversion status')
                return None
            if drdy:
                data = self._rdata()
                if data is None:
                    log.error('ADS1219 failed to query conversion result')
                return data
            wait -= delay
            if wait <= 0:
                log.error('ADS1219 conversion timeout')
                return None                

    def exec_conversion_once(self, mux: int, gain: int, idle_sleep=time.sleep) -> float|None:
        """Executes single conversion given MUX and gain value. Returns floating point value or None on error."""
        data = self.exec_conversion_raw(mux, gain, idle_sleep)
        if not data:
            return None
        val = struct.unpack('>i', bytes(data + [0]))[0]
        FSR = 2.048 / gain
        return val * FSR / (1 << 31)

    def exec_conversion_compensate_offset(self, mux: int, gain: int = 0, idle_sleep=time.sleep) -> float|None:
        """Execute conversion with offset compensation. Returns floating point value or None on error."""
        val = self.exec_conversion_once(mux, gain, idle_sleep)
        off = self.exec_conversion_once(self.MUX_SHORT, gain, idle_sleep)
        if val is None or off is None:
            return None
        return val - off

    def exec_conversion(self, mux: int, gain: int = 0, idle_sleep=time.sleep) -> float|None:
        """Execute conversion(s) with optional oversampling. Returns floating point value or None on error."""
        total, cnt = 0, max(1, self.OS)
        for _ in range(cnt): # oversampling loop
            if not self.OC:
                val = self.exec_conversion_once(mux, gain, idle_sleep)
            else:
                val = self.exec_conversion_compensate_offset(mux, gain, idle_sleep)
            if val is None:
                return None
            total += val
        return total / cnt

    def init(self, nchannels: int = 1):
        """
        Initialize device setting the number of channels we are going to read.
        Should be called before the first query_raw call.
        """
        assert 0 < nchannels <= self.NCHANNELS
        super().init(nchannels)
        try:
            res = self._reset()
            if not res:
                log.error('ADS1219 initialization failed')
                self.disconnected = True
                return
        except Exception as e:
            self.disconnected = True
            log.debug(e, exc_info=True)

    def query_raw(self, idle_sleep=time.sleep) -> Any|None:
        """Query data from device"""
        if not self.is_connected():
            return None
        try:
            data = []
            for c in range(self.channels):
                val = self.exec_conversion(self.MUX[c], self.GAIN[c], idle_sleep)
                if val is None:
                    self.disconnected = True
                    return None
                data.append(val)
            return data
        except Exception as e:
            self.disconnected = True
            log.debug(e, exc_info=True)
            return None

    def get_value(self, data, channel: int = 0) -> float:
        """Retrieve floating point value for the given channel"""
        assert 0 <= channel < self.channels
        if not data:
            return Device.INVALID_VALUE
        return data[channel]

    def get_mode(self, data, channel: int = 0) -> str:
        """Returns measurement mode and units description string"""
        if not data:
            return ''
        return 'V'

if __name__ == '__main__':
    logging.basicConfig(level=logging.DEBUG)
    if dev := ADS1219Device.open():
        print(dev)
        dev.set_mux(dev.MUX_SHORT)
        dev.OC = 1
        dev.OS = 8
        with dev:
            dev.init()
            while dev.is_connected():
                data = dev.query_raw()
                print(dev.get_value(data), dev.get_mode(data))
