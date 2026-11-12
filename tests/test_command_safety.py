"""Host checks of the erase and unknown-command source branches; no MCU simulator."""
from pathlib import Path
import os
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


def branch(source, marker):
    start = source.index('{', source.index(marker))
    depth, end = 1, start + 1
    while depth:
        if source[end] == '{': depth += 1
        if source[end] == '}': depth -= 1
        end += 1
    return source[start + 1:end - 1]


class CommandSafety(unittest.TestCase):
    def test_generated_configuration(self):
        config = (ROOT/'build/x192a3/config.h').read_text()
        self.assertNotIn('#define ENABLE_LOCK_BITS', config)
        self.assertIn('#define ENABLE_FUSE_BITS', config)
        self.assertIn('#define ENABLE_UNKNOWN_COMMAND_LIMIT 2', config)

    def test_erase_preserves_settings_and_json_exits(self):
        source = (ROOT/'src/xboot.c').read_text()
        erase = branch(source, 'else if (val == CMD_CHIP_ERASE)')
        unknown = branch(source, 'else if (val != CMD_SYNC)')
        code = r'''
#include <assert.h>
#include <stdint.h>
#define ENABLE_UNKNOWN_COMMAND_LIMIT 2
#define REPLY_ACK 13
#define REPLY_ERROR '?'
static int app_erases, eeprom_erases, replies;
static void Flash_EraseApplicationSection(void) {app_erases++;}
static void SP_WaitForSPM(void) {}
static void EEPROM_erase_all(void) {eeprom_erases++;}
static void send_char(unsigned char c) {(void)c;replies++;}
static uint8_t in_bootloader, unknown_commands, known_command;
static void consume(unsigned char val) {
    if (!in_bootloader) return;
    known_command=1;
    if (val=='e') { /*ERASE_BODY*/ }
    else if (val=='S' || val==27) {}
    else { /*UNKNOWN_BODY*/ }
    if (known_command) unknown_commands=0;
}
int main(void) {
    (void)EEPROM_erase_all;
    in_bootloader=1;consume('e');assert(app_erases==1 && !eeprom_erases);
    const char *json="{\"clear\":null}\n";
    for(const char *p=json;*p;p++)consume(*p);
    assert(!in_bootloader && app_erases==1 && !eeprom_erases);
    in_bootloader=1;unknown_commands=0;
    consume('l');assert(in_bootloader);consume('l');assert(!in_bootloader);
    in_bootloader=1;unknown_commands=0;
    consume('?');consume('S');consume('?');assert(in_bootloader);
    consume('?');assert(!in_bootloader);
}
'''.replace('/*ERASE_BODY*/', erase).replace('/*UNKNOWN_BODY*/', unknown)
        with tempfile.TemporaryDirectory(dir=os.environ.get('TMPDIR')) as work:
            c, exe = Path(work)/'test.c', Path(work)/'test'
            c.write_text(code)
            subprocess.run(['cc','-std=c99','-Wall','-Wextra','-Werror',str(c),'-o',str(exe)],check=True)
            subprocess.run([str(exe)],check=True)
