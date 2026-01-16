# CS1237 Support
#
# Copyright (C) 2026 (GalaxyMaster) <galaxy4public@users.noreply.github.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
from . import bulk_sensor

#
# Constants
#
UPDATE_INTERVAL = 0.10
SAMPLE_ERROR_DESYNC = -0x80000000
SAMPLE_ERROR_LONG_READ = 0x40000000

CS1237_CH_SEL = {'load_cell': 0, 'reserved': 1, 'temperature': 2, 'calibration': 3}
CS1237_PGA_SEL = {1: 0, 2: 4, 64: 8, 128: 12}
CS1237_SPEED_SEL = {10: 0, 40: 16, 640: 32, 1280: 48}

# Correction method: At a certain temperature point A, use the temperature
# sensor to measure the code to get the code value Yao.  Then, the
# temperature corresponding to other temperature point B = Yb+(273.15+A)Ya-273.15
# The unit of A temperature is Celsius. Ya is the temperature code value
# corresponding to point A. Yb is the temperature code value corresponding
# to point B.

# Implementation of CS1237
class CS1237Base:
    def __init__(self, config, sensor_type,
                 sample_rate_options, default_sample_rate,
                 gain_options, default_gain):
        self.printer = printer = config.get_printer()
        self.name = config.get_name().split()[-1]
        self.last_error_count = 0
        self.consecutive_fails = 0
        self.sensor_type = sensor_type
        # Chip options
        dout_pin_name = config.get('dout_pin')
        sclk_pin_name = config.get('sclk_pin')
        ppins = printer.lookup_object('pins')
        dout_ppin = ppins.lookup_pin(dout_pin_name)
        sclk_ppin = ppins.lookup_pin(sclk_pin_name)
        self.mcu = mcu = dout_ppin['chip']
        self.oid = mcu.create_oid()
        if sclk_ppin['chip'] is not mcu:
            raise config.error("%s config error: All pins must be "
                               "connected to the same MCU" % (self.name,))
        self.dout_pin = dout_ppin['pin']
        self.sclk_pin = sclk_ppin['pin']
        # Samples per second choices
        self.sps = config.getchoice('sample_rate', sample_rate_options,
                                    default=default_sample_rate)
        # gain/channel choices
        self.gain_channel = int(config.getchoice('gain', gain_options,
                                                 default=default_gain))
        self.config_byte = (self.sps | self.gain_channel)
        ## Bulk Sensor Setup
        self.bulk_queue = bulk_sensor.BulkDataQueue(mcu, oid=self.oid)
        # Clock tracking
        chip_smooth = self.sps * UPDATE_INTERVAL * 2
        self.ffreader = bulk_sensor.FixedFreqReader(mcu, chip_smooth, "<i")
        # Process messages in batches
        self.batch_bulk = bulk_sensor.BatchBulkHelper(
            self.printer, self._process_batch, self._start_measurements,
            self._finish_measurements, UPDATE_INTERVAL)
        # Command Configuration
        self.query_cs1237_cmd = None
        self.attach_probe_cmd = None
        mcu.add_config_cmd(
            "config_cs1237 oid=%c dout_pin=%s sclk_pin=%s"
            % (self.oid, self.dout_pin, self.sclk_pin))
        mcu.add_config_cmd("query_cs1237 oid=%c rest_ticks=0"
                           % (self.oid,), on_restart=True)

        mcu.register_config_callback(self._build_config)

    def _build_config(self):
        cmdqueue = self.mcu.alloc_command_queue()
        self.query_cs1237_cmd = self.mcu.lookup_command(
            "query_cs1237 oid=%c rest_ticks=%u",
            cq=cmdqueue)
        self.cs1237_setup_home_cmd = self.mcu.lookup_command(
            "cs1237_setup_home oid=%c clock=%u threshold=%u trsync_oid=%c trigger_reason=%c error_reason=%c",
            cq=cmdqueue)
        self.query_cs1237_home_state_cmd = self.mcu.lookup_query_command(
            "query_cs1237_home_state oid=%c",
            "cs1237_home_state oid=%c homing=%c trigger_clock=%u",
            oid=self.oid, cq=cmdqueue)
        self.query_cs1237_begin_cmd = self.mcu.lookup_query_command(
            "query_cs1237_begin oid=%c config=%u",
            "query_cs1237_begin_read oid=%c config=%u",
            self.oid)
        self.query_cs1237_update_cmd = self.mcu.lookup_query_command(
            "query_cs1237_zero oid=%c",
            "query_cs1237_zero_read oid=%c data=%*s",
            self.oid)
        self.query_cs1237_end_cmd = self.mcu.lookup_query_command(
            "query_cs1237_read oid=%c reg=%u read_len=%u",
            "query_cs1237_data oid=%c data=%*s",
            self.oid)
        self.query_cs1237_config_read_cmd = self.mcu.lookup_query_command(
            "query_cs1237_config_r oid=%c",
            "query_cs1237_zero_config_read oid=%c config=%u",
            self.oid)
        self.query_cs1237_zero_read_cmd = self.mcu.lookup_query_command(
            "query_cs1237_zero_read_only oid=%c",
            "query_cs1237_zero_read_o oid=%c data=%*s",
            self.oid)

    def get_mcu(self):
        return self.mcu

    def get_samples_per_second(self):
        return self.sps

    # returns a tuple of the minimum and maximum value of the sensor, used to
    # detect if a data value is saturated
    def get_range(self):
        return -0x800000, 0x7FFFFF

    # add_client interface, direct pass through to bulk_sensor API
    def add_client(self, callback):
        self.batch_bulk.add_client(callback)

    # Measurement decoding
    def _convert_samples(self, samples):
        adc_factor = 1. / (1 << 23)
        count = 0
        for ptime, val in samples:
            if val == SAMPLE_ERROR_DESYNC or val == SAMPLE_ERROR_LONG_READ:
                self.last_error_count += 1
                break  # additional errors are duplicates
            samples[count] = (round(ptime, 6), val, round(val * adc_factor, 9))
            count += 1
        del samples[count:]

    # Start, stop, and process message batches
    def _start_measurements(self):
        self.consecutive_fails = 0
        self.last_error_count = 0
        # Start bulk reading
        rest_ticks = self.mcu.seconds_to_clock(1. / (10. * self.sps))
        self.query_cs1237_cmd.send([self.oid, rest_ticks])
        logging.info("%s starting '%s' measurements",
                     self.sensor_type, self.name)
        # Initialize clock tracking
        self.ffreader.note_start()

    def _finish_measurements(self):
        # don't use serial connection after shutdown
        if self.printer.is_shutdown():
            return
        # Halt bulk reading
        self.query_cs1237_cmd.send_wait_ack([self.oid, 0])
        self.ffreader.note_end()
        logging.info("%s finished '%s' measurements",
                    self.sensor_type, self.name)

    def _process_batch(self, eventtime):
        prev_overflows = self.ffreader.get_last_overflows()
        prev_error_count = self.last_error_count
        samples = self.ffreader.pull_samples()
        self._convert_samples(samples)
        overflows = self.ffreader.get_last_overflows() - prev_overflows
        errors = self.last_error_count - prev_error_count
        if errors > 0:
            logging.error("%s: Forced sensor restart due to error", self.name)
            self._finish_measurements()
            self._start_measurements()
        elif overflows > 0:
            self.consecutive_fails += 1
            if self.consecutive_fails > 4:
                logging.error("%s: Forced sensor restart due to overflows",
                              self.name)
                self._finish_measurements()
                self._start_measurements()
        else:
            self.consecutive_fails = 0
        return {'data': samples, 'errors': self.last_error_count,
                'overflows': self.ffreader.get_last_overflows()}

    def setup_home(self, print_time, trsync_oid, hit_reason, err_reason, rest_time):
        clock = self.mcu.print_time_to_clock(print_time)
        rest_ticks = self.mcu.print_time_to_clock(print_time + rest_time) - clock
        self.query_cs1237_cmd.send([self.oid, rest_ticks])
        self.cs1237_setup_home_cmd.send([self.oid, clock, self.adc_voltage_diff, trsync_oid, hit_reason, err_reason])

    def clear_home(self):
        self.cs1237_setup_home_cmd.send([self.oid, 0, 0, 0, 0, 0])
        if self.mcu.is_fileoutput():
            return 0.0
        params = self.query_cs1237_home_state_cmd.send([self.oid])
        tclock = self.mcu.clock32_to_clock64(params['trigger_clock'])
        self.query_cs1237_cmd.send([self.oid, 0])
        return self.mcu.clock_to_print_time(tclock)

    def zero_home(self):
        cb = self.query_cs1237_config_read_cmd.send([self.oid])
        config = cb['config']
        if config != self.config_byte:
            logging.info('WEIGHT:CS1237-RESTART')
            cb = self.query_cs1237_begin_cmd.send([self.oid, self.config_byte])
            config = cb['config']
        if config != self.config_byte:
            logging.info('WEIGHT:Sensor IC failure，check if the adapter board is working properly: 0x%x' % config)
        self.query_cs1237_update_cmd.send([self.oid])
        self.check_cs1237_zero()

    def check_cs1237_zero(self):
        cb = self.query_cs1237_config_read_cmd.send([self.oid])
        config = cb['config']
        if config != self.config_byte:
            logging.info('WEIGHT:CS1237-RESTART')
            cb = self.query_cs1237_begin_cmd.send([self.oid, self.config_byte])
            config = cb['config']
        if config != self.config_byte:
            logging.info('WEIGHT:Sensor IC failure，check if the adapter board is working properly: 0x%x' % config)
        bk = self.query_cs1237_zero_read_cmd.send([self.oid])
        d = bk['data']
        cs1237_zero = d[0] & 255 | (d[1] & 255) << 8 | (d[2] & 255) << 16 | (d[3] & 255) << 24
        cb1 = self.query_cs1237_end_cmd.send([self.oid, 0, 0])
        b = cb1['data']
        cs1237_data = b[0] & 255 | (b[1] & 255) << 8 | (b[2] & 255) << 16 | (b[3] & 255) << 24
        res = 0
        if cs1237_data > cs1237_zero:
            res = cs1237_data - cs1237_zero
        else:
            res = cs1237_zero - cs1237_data
        if res > 0.05:
            self.query_cs1237_update_cmd.send([self.oid])
            logging.info('WEIGHT:Need to be reset')

def CS1237(config):
    return CS1237Base(config, "cs1237",
                     # CS1237 sps options
                     CS1237_SPEED_SEL, 1280,
                     # CS1237 gain/channel options
                     CS1237_PGA_SEL, 128)


CS1237_SENSOR_TYPES = {
    "cs1237": CS1237,
}
