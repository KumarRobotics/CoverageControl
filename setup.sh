#!/usr/bin/env bash
print_usage() {
	printf "bash %s [-h|--help] [-d|--directory <workspace directory>] [-t|--torch] [--with-cuda] [--without-cuda] [--with-deps] [-g|--global]\n" "$0"
	printf "Builds and installs the C++ library, its headers and CMake package files.\n"
	printf "The python package is installed separately with 'pip install .' from the repository root.\n"
	printf "Options:\n"
	printf "  -h, --help                             : Prints this help message\n"
	printf "  -d, --directory <workspace directory>  : Builds and installs the package in the specified directory\n"
	printf "  -t, --torch                            : Also builds the CoverageControlTorch library\n"
	printf "  --with-cuda                            : Builds the package with CUDA support\n"
	printf "  --without-cuda                         : Builds the package without CUDA support\n"
	printf "                                           (default: CUDA is used if a CUDA compiler is found)\n"
	printf "  --with-deps                            : Installs the dependencies\n"
	printf "  -g, --global                           : Installs the package globally. Needs sudo permissions\n"
}

ORIG_INPUT_PARAMS="$@"

params="$(getopt -o d:htg -l directory:,help,torch,global,with-cuda,without-cuda,with-deps --name "$(basename "$0")" -- "$@")"

if [ $? -ne 0 ]
then
	print_usage
	exit 1
fi

eval set -- "$params"
echo "Params: $params"
unset params

WITH_TORCH=0
WITH_DEPS=false
while true; do
	case ${1} in
		-h|--help) print_usage; exit 0;;
		-t|--torch) WITH_TORCH=ON; shift;;
		-d|--directory) WS_DIR+=("${2}");shift 2;;
		-g|--global) GLOBAL=true;shift;;
		--with-cuda) WITH_CUDA=ON;shift;;
		--without-cuda) WITH_CUDA=OFF;shift;;
		--with-deps) WITH_DEPS=true;shift;;
		--) shift;break;;
		*) print_usage
			exit 1 ;;
	esac
done

# Get directory of script
# https://stackoverflow.com/questions/59895/getting-the-source-directory-of-a-bash-script-from-within
DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null 2>&1 && pwd )"

if [[ ${WITH_DEPS} == "true" ]]
then
	echo "Installing dependencies"
	if [[ ${WS_DIR} ]]
	then
		INSTALL_DIR=${WS_DIR}/install/
		bash ${DIR}/utils/setup/install_dependencies.sh -d ${INSTALL_DIR} --cgal
	else
		bash ${DIR}/utils/setup/install_dependencies.sh --cgal
	fi
	if [ $? -ne 0 ]; then
		echo "deps build failed"
		exit 1
	fi
fi

bash ${DIR}/cppsrc/setup.sh ${ORIG_INPUT_PARAMS}
if [ $? -ne 0 ]; then
	echo "cppsrc build failed"
	exit 1
fi
