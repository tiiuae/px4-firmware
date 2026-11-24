#!/bin/bash -eux

usage() {
  set +x
  echo ""
  echo " usage: $0 <output-dir> <build-target>"
  echo "   output-dir : directory for output artifacts"
  echo "   build-target : supported build targets:"
  echo "     px4fwupdater"
  echo "     pixhawk"
  echo "     fmu-v6xrt"
  echo "     saluki-v1_default"
  echo "     saluki-v2_default"
  echo "     saluki-v2_amp"
  echo "     saluki-v2_flat"
  echo "     saluki-v2_custom_keys"
  echo "     saluki-pi_default"
  echo "     saluki-pi_amp"
  echo "     saluki-pi_flat"
  echo "     saluki-pi_custom_keys"
  echo "     saluki-v3_default"
  echo "     saluki-v3_amp"
  echo "     saluki-v3_flat"
  echo "     saluki-v3_custom_keys"
  echo "     saluki-nxp93_flat"
  echo "     saluki-nxp93_default"
  echo "     saluki-micro_default"
  echo "     saluki-ft_default"
  echo "     salukini_default"
  echo "     saluki-pro_default"
  echo "     imxrt1180-evk_default"
  echo "   The _default suffix may be omitted."
  echo
  exit 1
}
if [ -z ${SIGNING_ARGS+x} ]; then
  SIGNING_ARGS=""
else
  echo "using custom signing keys: ${SIGNING_ARGS}"
fi

if [ -z ${SIGNING_TOOL+x} ]; then
  SIGNING_TOOL=""
else
  echo "using custom signing tool: ${SIGNING_TOOL}"
fi

if [ -z ${SIGNING_KEY+x} ]; then
  SIGNING_KEY=""
fi

if [ -z ${HSM_TOKENDIR+x} ]; then
  HSM_TOKENDIR="${HOME}/softhsm/tokens/"
fi

if [ -z ${PKCS11_MODULE_PATH+x} ]; then
  PKCS11_MODULE_PATH=""
fi

dest_dir="${1:-}"
target="${2:-}"

if [[ "$target" == saluki* && "$target" != *_* ]]; then
  target="${target}_default"
fi

if [ -z "$dest_dir" ]; then
  usage
fi

version=$(git describe --always --tags --dirty | sed 's/^v//')
script_dir=$(dirname $(realpath $0))
dest_dir=$(realpath $1)
iname_env=tii_px4_build
hsm_iname_env=tii_px4_build_hsm

mkdir -p ${dest_dir}
pushd ${script_dir}

build_env="docker build --build-arg UID=$(id -u) --build-arg GID=$(id -g) --pull -f ./packaging/Dockerfile.build_env -t ${iname_env} ."
build_cmd_fw="docker run --rm -e PX4_INCREMENTAL=${PX4_INCREMENTAL:-0} -e SIGNING_KEY=${SIGNING_KEY} -e SIGNING_ARGS=${SIGNING_ARGS} -e SIGNING_TOOL=${SIGNING_TOOL} -v ${script_dir}:/px4-firmware/sources ${iname_env} ./packaging/build_px4fw.sh"
build_cmd_px4fwupdater="${script_dir}/packaging/build_px4fwupdater.sh -v ${version} -i ${dest_dir}"
hsm_build_env="docker build --build-arg UID=$(id -u) --build-arg GID=$(id -g) --pull -f ./packaging/Dockerfile.build_env_hsm -t ${hsm_iname_env} ."
hsm_build_cmd_fw="docker run --rm -e PX4_INCREMENTAL=${PX4_INCREMENTAL:-0} -e SIGNING_KEY=${SIGNING_KEY} -e PKCS11_MODULE_PATH=${PKCS11_MODULE_PATH} -e SIGNING_ARGS=${SIGNING_ARGS} -e SIGNING_TOOL=${SIGNING_TOOL} -v ${HSM_TOKENDIR}:/softhsm/tokens -v ${script_dir}:/px4-firmware/sources ${hsm_iname_env} ./packaging/build_px4fw.sh"

# Generate build_env
if [[ "$SIGNING_KEY" == "hsm" ]]; then
  $hsm_build_env
else
  if [ "${target}" != px4fwupdater ]; then
    $build_env
  fi
fi

json_output="{\"type\":\"px4-firmware\",\
              \"hw\":\"${target}\","
case $target in
  px4fwupdater)
    $build_cmd_px4fwupdater
    ;;
  pixhawk)
    $build_cmd_fw px4_fmu-v5x_ssrc
    cp ${script_dir}/build/px4_fmu-v5x_ssrc/px4_fmu-v5x_ssrc.px4 ${dest_dir}/px4_fmu-v5x_ssrc-${version}.px4
    ;;
  fmu-v6xrt)
    $build_cmd_fw px4_fmu-v6xrt_bootloader
    $build_cmd_fw px4_fmu-v6xrt_ssrc
    cp ${script_dir}/build/px4_fmu-v6xrt_bootloader/px4_fmu-v6xrt_bootloader.elf ${dest_dir}/px4_fmu-v6xrt_bootloader-${version}.elf
    cp ${script_dir}/build/px4_fmu-v6xrt_ssrc/px4_fmu-v6xrt_ssrc.px4 ${dest_dir}/px4_fmu-v6xrt_ssrc-${version}.px4
    ;;
  # on custom keys case we build _default target but SIGNING_ARGS env variable is set above in build_cmd_fw
  *_custom_keys)
    #set build target to match the output name of the targe
    build_target="ssrc_${target}"
    # as the targets has to be built with default names, we need to have separate env target name for build scripts
    build_target_env=$(echo ${build_target}|sed 's/custom_keys/default/g')

    $build_cmd_fw ${build_target_env}

    elf_target=${build_target_env}_kernel.elf
    if [ ! -f ${script_dir}/build/${build_target_env}/${elf_target} ]; then
      elf_target=${build_target_env}.elf
    fi

    # tar elf files
    files_to_tar="${elf_target}"
    if [ -d ${script_dir}/build/${build_target_env}/bin_debug ]; then
      files_to_tar+=" bin_debug"
    fi
    tar czf ${dest_dir}/${build_target}_app_elfs-${version}.tar.gz -C ${script_dir}/build/${build_target_env} ${files_to_tar}

    # copy px4 and map files
    cp ${script_dir}/build/${build_target_env}/${build_target_env}.px4 ${dest_dir}/${build_target}-${version}.px4
    cp ${script_dir}/build/${build_target_env}/${build_target_env}.map ${dest_dir}/${build_target}-${version}.map
    json_output+="\"filename\":\"${build_target}-${version}.px4\","
    px4_build_time=$(grep PX4_BUILD_TIME ${script_dir}/build/${build_target_env}/src/lib/version/build_git_version.h|awk '{print $3}')
    json_output+="\"px4_build_time\":\"${px4_build_time}\"}"
    ;;
  # handle all normal ssrc targets
  saluki*|imxrt1180-evk*)
    build_target="ssrc_${target}"
    if [[ ${SIGNING_KEY} = "hsm" ]]; then
      $hsm_build_cmd_fw ${build_target}
    else
      $build_cmd_fw ${build_target}
    fi

    elf_target=${build_target}_kernel.elf
    if [ ! -f ${script_dir}/build/${build_target}/${elf_target} ]; then
      elf_target=${build_target}.elf
    fi

    # tar elf files
    files_to_tar="${elf_target}"
    if [ -d ${script_dir}/build/${build_target}/bin_debug ]; then
      files_to_tar+=" bin_debug"
    fi
    tar czf ${dest_dir}/${build_target}_app_elfs-${version}.tar.gz -C ${script_dir}/build/${build_target} ${files_to_tar}

    # copy px4 and map files
    cp ${script_dir}/build/${build_target}/${build_target}.px4 ${dest_dir}/${build_target}-${version}.px4
    cp ${script_dir}/build/${build_target}/${build_target}.map ${dest_dir}/${build_target}-${version}.map
    json_output+="\"filename\":\"${build_target}-${version}.px4\","
    px4_build_time=$(grep PX4_BUILD_TIME ${script_dir}/build/${build_target}/src/lib/version/build_git_version.h|awk '{print $3}')
    json_output+="\"px4_build_time\":\"${px4_build_time}\"}"
    ;;
  *)
    usage
    ;;
esac

# save json output to target directory
echo $json_output > ${dest_dir}/ssrc_${target}-${version}.json

echo "Done"
