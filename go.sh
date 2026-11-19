#!/bin/bash
# 一键编译 + 烧录。用法：
#   在 Git Bash 里进入工程目录，执行： ./go.sh
# 作用：编译 Release 版本，成功后自动烧录到 STM32。
set -e

PROJ="C:/Users/AA/Desktop/stm32/ec-round2-260421312"
BUNDLES="/c/Users/AA/AppData/Local/stm32cube/bundles"

export PATH="$BUNDLES/gnu-tools-for-stm32/14.3.1+st.2/bin:$BUNDLES/gnu-tools-for-stm32/14.3.1+st.2/arm-none-eabi/bin:$BUNDLES/cmake/4.4.0+st.1/bin:$BUNDLES/ninja/1.13.2+st.1/bin:$PATH"

cd "$PROJ"

echo "=========== 1/2 编译 ==========="
if ninja -C build/Release -j1; then
  echo "编译成功"
else
  echo ""
  echo "xxx 编译失败！请检查刚才改的那一行有没有写错 xxx"
  exit 1
fi

echo ""
echo "=========== 2/2 烧录 ==========="
"$BUNDLES/programmer/2.23.0/bin/STM32_Programmer_CLI.exe" \
  -c port=SWD mode=UR reset=HWrst \
  -d "build/Release/ec-round2-260421312.elf" -v -rst 2>&1 | \
  grep -E "Download verified|Error|MCU Reset" || true

echo ""
echo "如果上面出现 Download verified successfully，说明烧录成功，可以看舵机了。"
