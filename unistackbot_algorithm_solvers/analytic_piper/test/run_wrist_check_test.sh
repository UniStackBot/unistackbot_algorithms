#!/usr/bin/env bash
# 球腕指纹判定测试 (g++ 直编, 同 unistackbot_common 组件测试型)。
# 用例: 合成正例/反例 (内置) + piper 真实 URDF 实测 (期望残差 88µm 量级)。
# 前置: unistackbot_description 已构建 (xacro 可用)。
set -euo pipefail
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG="$DIR/../.."                                # solvers 包根
SDK="$DIR/../../../unistackbot_algorithm"      # SDK 兄弟包 (urdf_fk 住 Pkg1)
DESC_SHARE="${UNISTACKBOT_DESC_SHARE:-$(ros2 pkg prefix --share unistackbot_description 2>/dev/null || true)}"
if [ -z "$DESC_SHARE" ]; then
	echo "需要 source 工作区 (ros2 pkg prefix 不可用)"; exit 1
fi

WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT

xacro "$DESC_SHARE/arms/piper/urdf/piper.urdf.xacro" \
	use_gripper:=false use_ros2_control:=false use_world:=false > "$WORK/piper_arm.urdf"
echo "piper 裸臂已展开: $WORK/piper_arm.urdf"

ROS_INC_FLAGS=()
for hdr in urdf_model/model.h urdf_parser/urdf_parser.h kdl_parser/kdl_parser.hpp kdl/frames.hpp; do
	for root in /opt/ros/humble /usr/include; do
		[ -d "$root" ] || continue
		hit=$(find "$root" -path "*/$hdr" -print -quit 2>/dev/null || true)
		if [ -n "$hit" ]; then
			ROS_INC_FLAGS+=(-I"${hit%/$hdr}")
			break
		fi
	done
done

ROS_LIB_FLAGS=()
for lib in libkdl_parser.so liburdfdom_model.so liborocos-kdl.so; do
	for root in /opt/ros/humble /usr/lib; do
		[ -d "$root" ] || continue
		hit=$(find "$root" -name "$lib" -print -quit 2>/dev/null || true)
		if [ -n "$hit" ]; then
			d=$(dirname "$hit")
			ROS_LIB_FLAGS+=(-L"$d" -Wl,-rpath,"$d")
			break
		fi
	done
done

# 两步编译 (2026-10-26 审核修 C4): 生成物 TU 带 pi_ 系出货 define, 适配层/测试不带
g++ -std=c++17 -O2 -Wall -Wextra -Wpedantic \
	-Wno-ignored-qualifiers -Wno-pedantic -Wno-unused-parameter -Wconversion \
	-DIKFAST_CLIBRARY -DIKFAST_NO_MAIN -DIKFAST_NAMESPACE=piper_ikfast \
	-I"$PKG" -I/usr/include/eigen3 "${ROS_INC_FLAGS[@]}" \
	-c "$PKG/analytic_piper/piper_ikfast.cpp" -o "$WORK/ikfast.o"
g++ -std=c++17 -O2 -Wall -Wextra -Wpedantic -Wconversion \
	-I"$PKG" -I"$SDK" -I"${RC_CONTRACT_INCLUDE:-${UNISTACKBOT_COMMON_DIR:-$SDK/../../unistackbot_common}/unistackbot_contract/include}" -I/usr/include/eigen3 \
	"${ROS_INC_FLAGS[@]}" \
	"$DIR/test_wrist_fingerprint.cpp" "$PKG/analytic_piper/analytic_piper.cpp" \
	"$SDK/urdf_fk/urdf_fk.cpp" "$WORK/ikfast.o" -o "$WORK/test_wrist" \
	"${ROS_LIB_FLAGS[@]}" -lurdfdom_model -lorocos-kdl -lkdl_parser
"$WORK/test_wrist" "$WORK/piper_arm.urdf" base_link link6
