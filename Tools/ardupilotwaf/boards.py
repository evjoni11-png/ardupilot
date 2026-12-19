# encoding: utf-8

# flake8: noqa

from collections import OrderedDict
import re
import sys, os
import fnmatch
import platform
import glob

import waflib
from waflib import Utils, Context
from waflib.Configure import conf
import json
_board_classes = {}
_board = None

# modify our search path:
sys.path.append(os.path.join(os.path.dirname(os.path.realpath(__file__)), '../../libraries/AP_HAL_ChibiOS/hwdef/scripts'))
import chibios_hwdef
import build_options

def build_option_value(options, opt):
    '''1 or 0 if build option opt was given to waf configure, else None.
    options is the dict of configure options'''
    enable_option = opt.config_option().replace("-","_")
    disable_option = "disable_" + enable_option[len("enable-"):]
    # optparse stores --enable-foo-bar as enable_foo_bar
    lower_disable_option = disable_option.lower()
    lower_enable_option = enable_option.lower()
    if options.get(enable_option) or options.get(lower_enable_option):
        return 1
    if options.get(disable_option) or options.get(lower_disable_option):
        return 0
    return None

def build_option_defines(options):
    '''{define: 0 or 1} for the build options given to waf configure, for
    the hwdef scripts to write those values in hwdef.h'''
    values = {opt.define: build_option_value(options, opt) for opt in build_options.BUILD_OPTIONS}
    return {d: v for d, v in values.items() if v is not None}

def add_optimisation(env, level):
    '''use the same optimisation level for C and C++'''
    env.CFLAGS += [level]
    env.CXXFLAGS += [level]

class BoardMeta(type):
    def __init__(cls, name, bases, dct):
        super(BoardMeta, cls).__init__(name, bases, dct)

        if 'abstract' not in cls.__dict__:
            cls.abstract = False
        if cls.abstract:
            return

        if not hasattr(cls, 'toolchain'):
            cls.toolchain = 'native'

        board_name = getattr(cls, 'name', name)
        if board_name in _board_classes:
            raise Exception('board named %s already exists' % board_name)
        _board_classes[board_name] = cls

class Board:
    abstract = True

    def __init__(self):
        self.with_can = False
        self.with_littlefs = False

    def configure(self, cfg):
        cfg.env.TOOLCHAIN = cfg.options.toolchain or self.toolchain
        if hasattr(self,'configure_toolchain'):
            self.configure_toolchain(cfg)
        else:
            cfg.load('toolchain')
        cfg.load('cxx_checks')

        # don't check elf symbols by default
        cfg.env.CHECK_SYMBOLS = False

        env = waflib.ConfigSet.ConfigSet()
        def srcpath(path):
            return cfg.srcnode.make_node(path).abspath()
        env.SRCROOT = srcpath('')

        self.configure_env(cfg, env)

        if ((getattr(cfg.options, 'enable_USB_debug', False) or
             getattr(cfg.options, 'enable_usb_debug', False) or
             getattr(cfg.options, 'enable_USB_debug_startup_wait', False) or
             getattr(cfg.options, 'enable_usb_debug_startup_wait', False)) and
                not isinstance(self, chibios)):
            cfg.fatal('--enable-USB-debug requires an STM32H7 ChibiOS board')

        # Preserve our allocator's zero initialisation across construction.
        # scan-build compiles with gcc but analyses with clang, which rejects
        # -flifetime-dse and then silently skips the analysis
        analyser = any(os.path.basename(c) == 'c++-analyzer' for c in cfg.env.CXX)
        if 'clang++' in cfg.env.COMPILER_CXX or cfg.env.TOOLCHAIN == 'emscripten' or analyser:
            # Clang can elide calls to our replacement operator new entirely.
            zero_init_flag = '-fno-builtin'
        else:
            zero_init_flag = '-flifetime-dse=1'
        env.CXXFLAGS += [zero_init_flag]
        # Board configure_env methods may replace LINKFLAGS, so add this here
        # to preserve the same behaviour during LTO. QURT invokes hexagon-link
        # directly, which does not accept compiler flags.
        if env.BOARD_CLASS != 'QURT':
            env.LINKFLAGS += [zero_init_flag]

        self.disable_buggy_compiler_warnings(cfg, env)

        # Setup scripting:
        env.DEFINES.update(
            LUA_32BITS = 1,
        )

        env.AP_LIBRARIES += [
            'AP_Scripting',
            'AP_Scripting/lua/src',
        ]

        if cfg.options.enable_scripting:
            env.DEFINES.update(
                AP_SCRIPTING_LUA_ENABLED = 1,
            )
        elif cfg.options.disable_scripting:
            env.DEFINES.update(
                AP_SCRIPTING_LUA_ENABLED = 0,
            )

        # embed any scripts from ROMFS/scripts
        if os.path.exists('ROMFS/scripts'):
            for f in os.listdir('ROMFS/scripts'):
                if fnmatch.fnmatch(f, "*.lua"):
                    env.ROMFS_FILES += [('scripts/'+f,'ROMFS/scripts/'+f)]

        # allow GCS disable for AP_DAL example
        if cfg.options.no_gcs:
            env.CXXFLAGS += ['-DHAL_GCS_ENABLED=0']

        # Setup DDS
        if env.BOARD_CLASS == "ChibiOS" or env.BOARD_CLASS == "Linux":
            # need to check the hwdef.h file for the board to see if dds is enabled
            # the issue here is that we need to configure the env properly to include
            # the DDS library, but the definition is the the hwdef file
            # and can be overridden by the commandline options
            with open(env.BUILDROOT + "/hwdef.h", 'r', encoding="utf8") as file:
                if "#define AP_DDS_ENABLED 1" in file.read():
                    # Enable DDS if the hwdef file has it enabled
                    cfg.env.OPTIONS['enable_DDS'] = True
                elif cfg.env.OPTIONS.get('enable_DDS', False):
                    # Add the define enabled if the hwdef file does not have it and the commandline option is set
                    env.DEFINES.update(
                        AP_DDS_ENABLED=1,
                    )
                else:
                    # Add the define disabled if the hwdef file does not have it and the commandline option is not set
                    env.DEFINES.update(
                        AP_DDS_ENABLED=0,
                    )
        else:
            if cfg.options.enable_DDS:
                env.DEFINES.update(
                    AP_DDS_ENABLED=1,
                )
            else:
                env.DEFINES.update(
                    AP_DDS_ENABLED=0,
                )

        # setup for supporting onvif cam control
        if cfg.options.enable_onvif:
            cfg.recurse('libraries/AP_ONVIF')
            env.ENABLE_ONVIF = True
            env.ROMFS_FILES += [('scripts/ONVIF_Camera_Control.lua',
                                'libraries/AP_Scripting/applets/ONVIF_Camera_Control.lua')]
            env.DEFINES.update(
                ENABLE_ONVIF=1,
                SCRIPTING_ENABLE_DEFAULT=1,
            )
            env.AP_LIBRARIES += [
                'AP_ONVIF'
            ]
        else:
            env.ENABLE_ONVIF = False
            env.DEFINES.update(
                ENABLE_ONVIF=0,
            )

        # allow enable of OpenDroneID for any board
        if cfg.options.enable_opendroneid:
            env.ENABLE_OPENDRONEID = True
            env.DEFINES.update(
                AP_OPENDRONEID_ENABLED=1,
            )
            cfg.msg("Enabled OpenDroneID", 'yes')
        else:
            cfg.msg("Enabled OpenDroneID", 'no', color='YELLOW')

        # allow enable of firmware ID checking for any board
        if cfg.options.enable_check_firmware:
            env.CHECK_FIRMWARE_ENABLED = True
            env.DEFINES.update(
                AP_CHECK_FIRMWARE_ENABLED=1,
            )
            cfg.msg("Enabled firmware ID checking", 'yes')
        else:
            cfg.msg("Enabled firmware ID checking", 'no', color='YELLOW')

        if cfg.options.enable_gps_logging:
            env.DEFINES.update(
                AP_GPS_DEBUG_LOGGING_ENABLED=1,
            )
            cfg.msg("GPS Debug Logging", 'yes')
        else:
            cfg.msg("GPS Debug Logging", 'no', color='YELLOW')

        # support enabling any option in build_options.py
        for opt in build_options.BUILD_OPTIONS:
            value = build_option_value(vars(cfg.options), opt)
            if value is None:
                continue
            env.CXXFLAGS += ['-D%s=%u' % (opt.define, value)]
            if value:
                cfg.msg("Enabled %s" % opt.label, 'yes', color='GREEN')
            else:
                cfg.msg("Enabled %s" % opt.label, 'no', color='YELLOW')
            # the option replaces any default a board set for this define:
            # DEFINES and ap_config.h come after CXXFLAGS, so they would win
            env.DEFINES.pop(opt.define, None)
            if cfg.is_defined(opt.define):
                cfg.undefine(opt.define)

        # support embedding lua drivers and applets
        driver_list = glob.glob(os.path.join(Context.run_dir, "libraries/AP_Scripting/drivers/*.lua"))
        applet_list = glob.glob(os.path.join(Context.run_dir, "libraries/AP_Scripting/applets/*.lua"))
        for d in driver_list + applet_list:
            bname = os.path.basename(d)
            embed_name = bname[:-4]
            embed_option = f"embed-{embed_name}".replace("-","_")
            if getattr(cfg.options, embed_option, False):
                env.ROMFS_FILES += [(f'scripts/{bname}', d)]
                cfg.msg(f"Embedded {bname}", 'yes', color='GREEN')

        if cfg.options.disable_networking:
            env.CXXFLAGS += ['-DAP_NETWORKING_ENABLED=0']

        if cfg.options.enable_networking_tests:
            env.CXXFLAGS += ['-DAP_NETWORKING_TESTS_ENABLED=1']

        if cfg.options.enable_iomcu_profiled_support:
            env.CXXFLAGS += ['-DAP_IOMCU_PROFILED_SUPPORT_ENABLED=1']

        d = env.get_merged_dict()
        # Always prepend so that arguments passed in the command line get
        # the priority.
        for k, val in d.items():
            # Dictionaries (like 'DEFINES') are converted to lists to
            # conform to waf conventions.
            if isinstance(val, dict):
                keys = list(val.keys())
                if not isinstance(val, OrderedDict):
                    keys.sort()
                val = ['%s=%s' % (vk, val[vk]) for vk in keys]

            if k in cfg.env and isinstance(cfg.env[k], list):
                cfg.env.prepend_value(k, val)
            else:
                cfg.env[k] = val

        cfg.ap_common_checks()

        cfg.env.prepend_value('INCLUDES', [
            cfg.srcnode.find_dir('libraries/AP_Common/missing').abspath()
        ])
        if os.path.exists(os.path.join(env.SRCROOT, '.vscode/c_cpp_properties.json')) and 'AP_NO_COMPILE_COMMANDS' not in os.environ:
            # change c_cpp_properties.json configure the VSCode Intellisense env
            c_cpp_properties = json.load(open(os.path.join(env.SRCROOT, '.vscode/c_cpp_properties.json')))
            for config in c_cpp_properties['configurations']:
                config['compileCommands'] = "${workspaceFolder}/build/%s/compile_commands.json" % self.get_name()
            json.dump(c_cpp_properties, open(os.path.join(env.SRCROOT, './.vscode/c_cpp_properties.json'), 'w'), indent=4)
            cfg.msg("Configured VSCode Intellisense", 'yes')
        else:
            cfg.msg("Configured VSCode Intellisense:", 'no', color='YELLOW')

    def cc_version_gte(self, cfg, want_major, want_minor):
        if cfg.env.TOOLCHAIN == "custom":
            return True
        (major, minor, patchlevel) = cfg.env.CC_VERSION
        return (int(major) > want_major or
                (int(major) == want_major and int(minor) >= want_minor))

    def cc_version_lte(self, cfg, want_major, want_minor):
        if cfg.env.TOOLCHAIN == "custom":
            return True
        (major, minor, patchlevel) = cfg.env.CC_VERSION
        return (int(major) < want_major or
                (int(major) == want_major and int(minor) <= want_minor))

    def configure_coverage(self, cfg):
        """Apply the coverage flags.

        Called after the configure checks have run, rather than from
        configure_env: cfg.check() links small probe programs, and
        instrumenting those drags in libgcov, whose malloc call
        -Wl,--wrap,malloc rewrites into an undefined __wrap_malloc.  The
        probe then fails to link and waf records the feature it was
        probing for as missing.
        """
        if not cfg.env.COVERAGE:
            return
        cfg.env.CFLAGS += ['-fprofile-arcs', '-ftest-coverage']
        cfg.env.CXXFLAGS += ['-fprofile-arcs', '-ftest-coverage']
        cfg.env.LINKFLAGS += ['-lgcov', '-coverage']
        # cfg.env is post-merge, where DEFINES is a list of NAME=value
        cfg.env.DEFINES += ['HAL_COVERAGE_BUILD=1']

    def disable_buggy_compiler_warnings(self, cfg, env):
        '''stop warnings which are buggy in some compilers being errors.'''
        if 'clang' in cfg.env.COMPILER_CXX:
            return
        if not (self.cc_version_gte(cfg, 14, 0) and self.cc_version_lte(cfg, 16, 2)):
            return
        # https://github.com/ArduPilot/ardupilot/issues/33206
        # TODO: readdress following a 16.3+ release
        env.CXXFLAGS += [
            '-Wno-error=maybe-uninitialized',
            '-Wno-error=array-bounds',
        ]

    def configure_env(self, cfg, env):
        # Use a dictionary instead of the conventional list for definitions to
        # make easy to override them. Convert back to list before consumption.
        env.DEFINES = {}

        env.with_can = self.with_can

        # potentially set extra defines from an environment variable:
        if cfg.options.define is not None:
            for d in cfg.options.define:
                (n, sep, v) = d.partition("=")
                # -DFOO defines FOO as 1, -DFOO= defines it as empty
                cfg.msg("Defining: %s" % (n, ), (v or '(empty)') if sep else '1')
                env.CFLAGS += ['-D%s' % d]
                env.CXXFLAGS += ['-D%s' % d]

        env.CFLAGS += [
            '-ffunction-sections',
            '-fdata-sections',
            '-fsigned-char',

            '-Wall',
            '-Wextra',
            '-Werror=format',
            '-Wpointer-arith',
            '-Werror=cast-align',
            '-Wno-missing-field-initializers',
            '-Wno-unused-parameter',
            '-Wno-redundant-decls',
            '-Wno-unknown-pragmas',
            '-Wno-trigraphs',
            '-Werror=shadow',
            '-Werror=return-type',
            '-Werror=unused-result',
            '-Werror=unused-variable',
            '-Werror=narrowing',
            '-Werror=attributes',
            '-Werror=overflow',
            '-Werror=parentheses',
            '-Werror=format-extra-args',
            '-Werror=ignored-qualifiers',
            '-Werror=undef',
            '-Werror=deprecated-declarations',
            '-DARDUPILOT_BUILD',
        ]

        if cfg.options.scripting_checks:
            env.DEFINES.update(
                AP_SCRIPTING_CHECKS = 1,
                )

        cfg.msg("CXX Compiler", "%s %s"  % (cfg.env.COMPILER_CXX, ".".join(cfg.env.CC_VERSION)))

        if cfg.options.assert_cc_version:
            cfg.msg("Checking compiler", "%s %s"  % (cfg.options.assert_cc_version, ".".join(cfg.env.CC_VERSION)))
            have_version = cfg.env.COMPILER_CXX+"-"+'.'.join(list(cfg.env.CC_VERSION))
            want_version = cfg.options.assert_cc_version
            if have_version != want_version:
                cfg.fatal("cc version mismatch: %s should be %s" % (have_version, want_version))

        # ensure that if you are using clang you're using it for both
        # C and C++!
        if (("clang" in cfg.env.COMPILER_CC and "clang" not in cfg.env.COMPILER_CXX) or
            ("clang" not in cfg.env.COMPILER_CC and "clang" in cfg.env.COMPILER_CXX)):
            cfg.fatal("Compiler mismatch; set CC and CXX to matching compilers (eg. CXX=clang++-19 CC=clang-19")

        if 'clang' in cfg.env.COMPILER_CC or cfg.env.TOOLCHAIN == 'emscripten':
            env.CFLAGS += [
                '-fcolor-diagnostics',
                '-Wno-gnu-designator',
                '-Wno-inconsistent-missing-override',
                '-Wno-mismatched-tags',
                '-Wno-gnu-variable-sized-type-not-at-end',
                '-Werror=implicit-fallthrough',
                '-cl-single-precision-constant',
                '-Wno-vla-extension',
                '-ftrapping-math',  # prevent re-ordering of sanity checks
            ]
        else:
            env.CFLAGS += [
                '-Wno-format-contains-nul',
                '-fsingle-precision-constant', # force const vals to be float , not double. so 100.0 means 100.0f
                '-Wcast-align=strict',
            ]

        # handle passing through DEBUG status into waf env:
        if cfg.env.DEBUG:
            env.DEFINES.update(
                HAL_DEBUG_BUILD = 1,
            )

        # handle setting of include-debug-symbols in CFLAGS:
        if cfg.env.DEBUG or cfg.options.debug_symbols:
            env.CFLAGS += [
                '-g',
            ]
        # adjust compiler optimisation when debugging:
        if cfg.env.DEBUG:
            env.CFLAGS += [
                '-O0',
            ]

        if cfg.options.bootloader:
            # don't let bootloaders try and pull scripting in
            cfg.options.disable_scripting = True

        if cfg.options.enable_math_check_indexes:
            env.CXXFLAGS += ['-DMATH_CHECK_INDEXES']

        if cfg.options.private_key:
            env.PRIVATE_KEY = cfg.options.private_key
            
        env.CXXFLAGS += [
            '-std=gnu++11',

            '-fdata-sections',
            '-ffunction-sections',
            '-fno-exceptions',
            '-fsigned-char',

            '-Wall',
            '-Wextra',
            '-Wpointer-arith',
            '-Wno-unused-parameter',
            '-Wno-missing-field-initializers',
            '-Wno-redundant-decls',
            '-Wno-unknown-pragmas',
            '-Wno-expansion-to-defined',
            '-Wno-invalid-offsetof',
            '-Werror=reorder',
            '-Werror=cast-align',
            '-Werror=attributes',
            '-Werror=format-security',
            '-Werror=format-extra-args',
            '-Werror=enum-compare',
            '-Werror=format',
            '-Werror=array-bounds',
            '-Werror=uninitialized',
            '-Werror=init-self',
            '-Werror=narrowing',
            '-Werror=return-type',
            '-Werror=switch',
            '-Werror=sign-compare',
            '-Werror=type-limits',
            '-Werror=undef',
            '-Werror=unused-result',
            '-Werror=shadow',
            '-Werror=unused-value',
            '-Werror=unused-variable',
            '-Werror=delete-non-virtual-dtor',
            '-Werror=deprecated-declarations',
            '-Wfatal-errors',
            '-Wno-trigraphs',
            '-Werror=parentheses',
            '-DARDUPILOT_BUILD',
            '-Wuninitialized',
            '-Warray-bounds',
        ]

        use_prefix_map = False
        if 'clang++' in cfg.env.COMPILER_CXX or cfg.env.TOOLCHAIN == 'emscripten':
            env.CXXFLAGS += [
                '-fcolor-diagnostics',

                '-Werror=address-of-packed-member',

                '-Werror=unknown-warning-option',
                '-Werror=inconsistent-missing-override',
                '-Werror=overloaded-virtual',

                # catch conversion issues:
                '-Werror=bitfield-enum-conversion',
                '-Werror=bool-conversion',
                '-Werror=constant-conversion',
                '-Werror=enum-conversion',
                '-Werror=int-conversion',
                '-Werror=literal-conversion',
                '-Werror=non-literal-null-conversion',
                '-Werror=null-conversion',
                '-Werror=objc-literal-conversion',
#                '-Werror=shorten-64-to-32',  # ARRAY_SIZE() creates this all over the place as the caller typically takes a uint32_t not a size_t
                '-Werror=string-conversion',
                #    '-Werror=sign-conversion', # can't use as we assign into AP_Int8 from uint8_ts

                '-Wno-gnu-designator',
                '-Wno-mismatched-tags',
                '-Wno-vla-extension',
                '-Wno-gnu-variable-sized-type-not-at-end',
                '-Werror=implicit-fallthrough',
                '-cl-single-precision-constant',
                '-ftrapping-math',  # prevent re-ordering of sanity checks
            ]
            if self.cc_version_gte(cfg, 10, 0):
                use_prefix_map = True
        else:
            env.CXXFLAGS += [
                '-Wno-format-contains-nul',
                '-Werror=unused-but-set-variable',
                '-fsingle-precision-constant',
                '-Wno-psabi',
                '-Wcast-align=strict',
            ]
            if self.cc_version_gte(cfg, 5, 2):
                env.CXXFLAGS += [
                    '-Werror=suggest-override',
                ]
            if self.cc_version_gte(cfg, 7, 4):
                env.CXXFLAGS += [
                    '-Werror=implicit-fallthrough',
                    '-Werror=maybe-uninitialized',
                    '-Werror=duplicated-cond',
                ]
            if self.cc_version_gte(cfg, 8, 0):
                use_prefix_map = True
            if self.cc_version_gte(cfg, 8, 4):
                env.CXXFLAGS += [
                    '-Werror=sizeof-pointer-div',
                ]
            if self.cc_version_gte(cfg, 13, 2):
                env.CXXFLAGS += [
                    '-Werror=use-after-free',
                ]
                env.CFLAGS += [
                    '-Werror=use-after-free',
                ]
            if self.cc_version_gte(cfg, 16, 1):
                env.CXXFLAGS += [
                    '-Werror=dangling-pointer',
                ]
                env.CFLAGS += [
                    '-Werror=dangling-pointer',
                ]

        if cfg.env.TOOLCHAIN == "custom":
            # the QURT board stuff should be extracting the compiler
            # version properly.  In the meantime, here's a really
            # awesome thing:
            use_prefix_map = False

        if use_prefix_map:
            # fixes to make __FILE__ and debug paths repeatable in .elf/.bin

            # build root including variant (e.g. by default build/sitl)
            bldnode = cfg.bldnode.make_node(cfg.variant)
            # compute source root path from the perspective of the exact build
            # root above. this path is (as far as we can tell) what waf
            # prefixes source files with when passing them to the compiler
            file_prefix = str(cfg.srcnode.path_from(bldnode))

            # now tell the compiler to remap that prefix to `../..` (the prefix
            # by default) so any stored source paths are independent of
            # wherever the build dir is and the debugger can find the source
            cfg.env.CFLAGS += [f"-ffile-prefix-map={file_prefix}=../.."]
            cfg.env.CXXFLAGS += [f"-ffile-prefix-map={file_prefix}=../.."]

        if cfg.options.Werror:
            errors = ['-Werror',
                      '-Werror=missing-declarations',
                      '-Werror=float-equal',
                      '-Werror=undef',
                    ]
            env.CFLAGS += errors
            env.CXXFLAGS += errors

        # handle setting of include-debug-symbols in CXXFLAGS:
        if cfg.env.DEBUG or cfg.options.debug_symbols:
            env.CXXFLAGS += [
                '-g',
            ]
        # adjust compiler optimisation when debugging:
        if cfg.env.DEBUG:
            env.CXXFLAGS += [
                '-O0',
            ]

        if cfg.env.DEST_OS == 'darwin':
            if self.cc_version_gte(cfg, 15, 0):
                env.LINKFLAGS += [
                    '-Wl,-dead_strip,-ld_classic',
                ]
            else:
                env.LINKFLAGS += [
                    '-Wl,-dead_strip',
                ]
        else:
            env.LINKFLAGS += [
                '-fno-exceptions',
                '-Wl,--gc-sections',
            ]

        if self.with_can:
            # for both AP_Perip and main fw enable deadlines
            env.DEFINES.update(CANARD_ENABLE_DEADLINE = 1)

            if not cfg.env.AP_PERIPH:
                env.AP_LIBRARIES += [
                    'AP_DroneCAN',
                    'modules/DroneCAN/libcanard/*.c',
                    ]
                if cfg.options.enable_dronecan_tests:
                    env.DEFINES.update(AP_TEST_DRONECAN_DRIVERS = 1)

                env.DEFINES.update(
                    DRONECAN_CXX_WRAPPERS = 1,
                    USE_USER_HELPERS = 1,
                    CANARD_ALLOCATE_SEM=1
                )



        if cfg.options.build_dates:
            env.build_dates = True

        # We always want to use PRI format macros
        cfg.define('__STDC_FORMAT_MACROS', 1)

        if cfg.options.postype_single:
            env.CXXFLAGS += ['-DHAL_WITH_POSTYPE_DOUBLE=0']
            
        if cfg.options.osd or cfg.options.osd_fonts:
            env.CXXFLAGS += ['-DOSD_ENABLED=1', '-DHAL_MSP_ENABLED=1']

        if cfg.options.osd_fonts:
            for f in os.listdir('libraries/AP_OSD/fonts'):
                if fnmatch.fnmatch(f, "font*bin"):
                    env.ROMFS_FILES += [(f,'libraries/AP_OSD/fonts/'+f)]

        if cfg.options.ekf_double:
            env.CXXFLAGS += ['-DHAL_WITH_EKF_DOUBLE=1']

        if cfg.options.ekf_single:
            env.CXXFLAGS += ['-DHAL_WITH_EKF_DOUBLE=0']

        if cfg.env.CONSISTENT_BUILDS:
            # if symbols are renamed we don't want them to affect the output:
            env.CXXFLAGS += ['-fno-rtti']
            # avoid different filenames for the same source file
            # affecting the compiler output:
            env.CXXFLAGS += ['-frandom-seed=4']  # ob. xkcd

            # Disable setting build ID in the ELF header.
            # This avoids flagging if two binaries differ in a way we don't care about.
            # MacOS (darwin) outputs (Mach-O, not ELF) do not need this.
            if cfg.env.DEST_OS != 'darwin':
                env.LDFLAGS += ['-Wl,--build-id=none']
            # squash all line numbers to be the number 17
            env.CXXFLAGS += [
                "-D__AP_LINE__=17",
            ]
        else:
            env.CXXFLAGS += [
                "-D__AP_LINE__=__LINE__",
            ]

        # add files from ROMFS_custom
        custom_dir = 'ROMFS_custom'
        if os.path.exists(custom_dir):
            for root, subdirs, files in os.walk(custom_dir):
                for f in files:
                    if fnmatch.fnmatch(f,"*~"):
                        # exclude emacs tmp files
                        continue
                    fname = root[len(custom_dir)+1:]+"/"+f
                    if fname.startswith("/"):
                        fname = fname[1:]
                    env.ROMFS_FILES += [(fname,root+"/"+f)]

    def pre_build(self, bld):
        '''pre-build hook that gets called before dynamic sources'''
        if bld.env.ROMFS_FILES:
            self.embed_ROMFS_files(bld)

    def build(self, bld):
        if bld.env.PICOLIBC:
            bld.load('picolibc')
        git_hash_ext = bld.git_head_hash(short=True, hash_abbrev=16)
        bld.ap_version_append_str('GIT_VERSION', bld.git_head_hash(short=True), "abcdef")
        bld.ap_version_append_str('GIT_VERSION_EXTENDED', git_hash_ext, "0123456789abcdef")
        bld.ap_version_append_int('GIT_VERSION_INT', int("0x" + bld.git_head_hash(short=True), base=16), 15)
        # this build root is mostly used as a temporary directory by SIM_JSBSim and probably needs to go
        bld.ap_version_append_str('AP_BUILD_ROOT', bld.srcnode.abspath(), "/tmp")

        if bld.env.build_dates:
            if bld.env.CONSISTENT_BUILDS:
                raise ValueError("can't enable consistent builds and build dates")

            import time
            ltime = time.localtime()
            bld.ap_version_append_int('BUILD_DATE_YEAR', ltime.tm_year)
            bld.ap_version_append_int('BUILD_DATE_MONTH', ltime.tm_mon)
            bld.ap_version_append_int('BUILD_DATE_DAY', ltime.tm_mday)

    def embed_ROMFS_files(self, ctx):
        '''embed some files using AP_ROMFS'''
        import embed
        header = ctx.bldnode.make_node('ap_romfs_embedded.h').abspath()
        if not embed.create_embedded_h(header, ctx.env.ROMFS_FILES, ctx.env.ROMFS_UNCOMPRESSED):
            ctx.fatal("Failed to created ap_romfs_embedded.h")

        ctx.env.CFLAGS += ['-DAP_ROMFS_ENABLED=1']
        ctx.env.CXXFLAGS += ['-DAP_ROMFS_ENABLED=1']

        # Allow lua to load from ROMFS if any lua files are added
        for file in ctx.env.ROMFS_FILES:
            if file[0].startswith("scripts") and file[0].endswith(".lua"):
                ctx.env.CXXFLAGS += ['-DHAL_HAVE_AP_ROMFS_EMBEDDED_LUA']
                break

Board = BoardMeta('Board', Board.__bases__, dict(Board.__dict__))

def add_dynamic_boards_chibios():
    '''add boards based on existence of hwdef.dat in subdirectories for ChibiOS'''
    add_dynamic_boards_from_hwdef_dir(chibios, 'libraries/AP_HAL_ChibiOS/hwdef')

def add_dynamic_boards_linux():
    '''add boards based on existence of hwdef.dat in subdirectories for '''
    add_dynamic_boards_from_hwdef_dir(LinuxBoard, 'libraries/AP_HAL_Linux/hwdef')

def add_dynamic_boards_qurt():
    '''add boards based on existence of hwdef.dat in subdirectories for '''
    add_dynamic_boards_from_hwdef_dir(QURTBoard, 'libraries/AP_HAL_QURT/hwdef')

def add_dynamic_boards_sitl():
    '''add boards based on existence of hwdef.dat in subdirectories for '''
    add_dynamic_boards_from_hwdef_dir(SITLBoard, 'libraries/AP_HAL_SITL/hwdef')

def add_dynamic_boards_from_hwdef_dir(base_type, hwdef_dir):
    '''add boards based on existence of hwdef.dat in subdirectory'''
    dirname, dirlist, filenames = next(os.walk(hwdef_dir))
    for d in dirlist:
        if d in _board_classes.keys():
            continue
        hwdef = os.path.join(dirname, d, 'hwdef.dat')
        hwdef_bl = os.path.join(dirname, d, 'hwdef-bl.dat')
        if os.path.exists(hwdef) or os.path.exists(hwdef_bl):
            newclass = type(d, (base_type,), {'name': d})

def add_dynamic_boards_esp32():
    '''add boards based on existence of hwdef.dat in subdirectories for ESP32'''
    dirname, dirlist, filenames = next(os.walk('libraries/AP_HAL_ESP32/hwdef'))
    for d in dirlist:
        if d in _board_classes.keys():
            continue
        hwdef = os.path.join(dirname, d, 'hwdef.dat')
        if os.path.exists(hwdef):
            mcu_esp32s3 = True if (d[0:7] == "esp32s3") else False
            if mcu_esp32s3:
                newclass = type(d, (esp32s3,), {'name': d})
            else:
                newclass = type(d, (esp32,), {'name': d})

def get_boards_names():
    add_dynamic_boards_chibios()
    add_dynamic_boards_esp32()
   
