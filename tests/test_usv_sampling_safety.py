"""AP_FLAKE8_CLEAN: host checks for the native sampling entry points."""

import pathlib
import shutil
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]


def function_body(source, signature):
    start = source.index('{', source.index(signature))
    depth = 1
    pos = start + 1
    while depth:
        depth += (source[pos] == '{') - (source[pos] == '}')
        pos += 1
    return source[start:pos]


@unittest.skipUnless(shutil.which('g++'), 'requires host g++ (run in WSL/Linux)')
class SamplingSafetyTests(unittest.TestCase):
    def compile_and_run(self, source):
        with tempfile.TemporaryDirectory() as directory:
            executable = pathlib.Path(directory) / 'sampling-test'
            subprocess.run(['g++', '-x', 'c++', '-std=c++11', '-Wall', '-Werror',
                            '-o', str(executable), '-'], input=source, text=True, check=True)
            subprocess.run([str(executable)], check=True)

    def test_native_sampling_and_lua_keep_separate_lifecycles(self):
        source = (ROOT / 'Rover/mode_auto.cpp').read_text()
        harness = r'''
#include <cassert>
#include <cstdint>

uint32_t now_ms = 1;
namespace AP_HAL { uint32_t millis() { return now_ms; } }
using AP_HAL::millis;
struct {
    struct { bool can_enter = true; bool enter() { return can_enter; } } mode_guided;
} rover;
namespace AP_Mission {
struct Mission_Command { struct { struct {
    uint8_t command = 1, timeout_s = 5;
    struct { float get() const { return 0; } } arg1, arg2;
    int16_t arg3 = 0, arg4 = 0;
} nav_script_time; } content; };
}
struct ModeAuto {
    enum class SubMode { Sampling, NavScriptTime };
    SubMode _submode = SubMode::Sampling;
    struct { bool done = false; uint16_t id = 0; uint32_t start_ms = 0;
        uint8_t command = 0, timeout_s = 0; float arg1 = 0, arg2 = 0;
        int16_t arg3 = 0, arg4 = 0; } nav_scripting;
    unsigned native_starts = 0;
    bool native_done = false;
    void start_usv_sampling(const AP_Mission::Mission_Command &) { native_starts++; }
    bool verify_usv_sampling() { return native_done; }
    void do_nav_script_time(const AP_Mission::Mission_Command& cmd);
    bool verify_nav_script_time();
};
'''
        for signature in ('void ModeAuto::do_nav_script_time(const AP_Mission::Mission_Command& cmd)',
                          'bool ModeAuto::verify_nav_script_time()'):
            harness += signature + function_body(source, signature) + '\n'
        harness += r'''
int main() {
    ModeAuto mode;
    AP_Mission::Mission_Command cmd;
    mode.do_nav_script_time(cmd);
    assert(mode.native_starts == 1);
    now_ms += 6000;
    assert(!mode.verify_nav_script_time());
    mode.native_done = true;
    assert(mode.verify_nav_script_time());

    cmd.content.nav_script_time.command = 2;
    mode.do_nav_script_time(cmd);
    assert(mode._submode == ModeAuto::SubMode::NavScriptTime);
    assert(!mode.verify_nav_script_time());
    now_ms += 6000;
    assert(mode.verify_nav_script_time());
    rover.mode_guided.can_enter = false;
    mode.do_nav_script_time(cmd);
    assert(mode.verify_nav_script_time());
    assert(mode.native_starts == 1);
}
'''
        self.compile_and_run(harness)

    def test_chibios_rng_fallback_writes_exactly_the_requested_bytes(self):
        source = (ROOT / 'libraries/AP_HAL_ChibiOS/Util.cpp').read_text()
        body = function_body(source, 'bool Util::get_random_vals(')
        harness = r'''
#include <cassert>
#include <cstdint>
#include <cstring>

#define HAL_USE_HW_RNG 1
#define RNG 1
size_t available;
size_t stm32_rand_generate_nonblocking(uint8_t* data, size_t) {
    memset(data, 0xAA, available);
    return available;
}
uint16_t get_random16() { return 0xAAAA; }
struct Util { bool get_random_vals(uint8_t* data, size_t size); };
bool Util::get_random_vals(uint8_t* data, size_t size) BODY

int main() {
    Util util;
    for (size_t size = 0; size <= 8; size++) {
        for (available = 0; available <= size; available++) {
            uint8_t data[10] {};
            assert(util.get_random_vals(data + 1, size));
            assert(data[0] == 0 && data[size + 1] == 0);
            for (size_t i = 1; i <= size; i++) {
                assert(data[i] == 0xAA);
            }
        }
    }
}
'''
        self.compile_and_run(harness.replace('BODY', body))


if __name__ == '__main__':
    unittest.main()
