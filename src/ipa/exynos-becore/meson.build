# SPDX-License-Identifier: CC0-1.0

subdir('algorithms')
subdir('data')

ipa_name = 'ipa_exynos_becore'

exynos_becore_ipa_sources = files([
    'exynos-becore.cpp',
    'tuning_tree.cpp',
])

exynos_becore_ipa_sources += exynos_becore_ipa_algorithms

# The distilled tone mapper's runtime, if it is installed.
#
# Optional on purpose.  Without it the tone mapper falls back to the fitted
# parametric model, which is what shipped before it and is still what runs
# wherever this library is absent -- so a build that cannot find it is a
# working camera with a weaker tone map, not a build failure.  The library is
# small, has no dependencies of its own and is linked statically: it and this
# IPA are built in lockstep from two checkouts that are not independently
# released, so there is no ABI here worth keeping.
hdrnet_dep = declare_dependency()
hdrnet_found = false
if cxx.has_header('hdrnet/ltm_net.h')
    hdrnet_lib = cxx.find_library('hdrnet', required : false)
    if hdrnet_lib.found()
        hdrnet_dep = declare_dependency(dependencies : hdrnet_lib,
                                        compile_args : ['-DHAVE_HDRNET=1'])
        hdrnet_found = true
    endif
endif
# declare_dependency() with nothing in it reports found(), so the flag is
# tracked separately rather than asked of the dependency.
summary({'HDRnet student runtime' : hdrnet_found},
        section : 'exynos-becore IPA')

mod = shared_module(ipa_name,
                    exynos_becore_ipa_sources,
                    name_prefix : '',
                    include_directories : [ipa_includes, libipa_includes],
                    dependencies : [libcamera_private, hdrnet_dep],
                    link_with : libipa,
                    install : true,
                    install_dir : ipa_install_dir)

if ipa_sign_module
    custom_target(ipa_name + '.so.sign',
                  input : mod,
                  output : ipa_name + '.so.sign',
                  command : [ipa_sign, ipa_priv_key, '@INPUT@', '@OUTPUT@'],
                  install : false,
                  build_by_default : true)
endif

ipa_names += ipa_name
