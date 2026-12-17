#!/usr/bin/env bash
set -euo pipefail

# FreeRTOS 管理五个任务子文件 —— 野火"指南者" STM32F103VET6
# 编译器：Keil ARMCC 5.05（MDK-ARM Lite 5.15）
PROJECT_DIR="$(cd "$(dirname "$0")" && pwd)"
KERNEL_INC="/d/Demo_Code/FreeRTOS-KernelV11.3.3/FreeRTOS-KernelV11.3.3/include"
PORT_INC="/d/Demo_Code/FreeRTOS-KernelV11.3.3/FreeRTOS-KernelV11.3.3/portable/RVDS/ARM_CM3"
ARM_BIN="/c/Keil_v5/ARM/ARMCC/bin"
ARMCC="$ARM_BIN/armcc.exe"
ARMASM="$ARM_BIN/armasm.exe"
ARMLINK="$ARM_BIN/armlink.exe"
FROMELF="$ARM_BIN/fromelf.exe"

DEST_DIR="${DEST_DIR:-/d/Demo_Code/Output}"
NAME="freertos_5tasks"
BUILD="$PROJECT_DIR/build"
OUT="$PROJECT_DIR/output"
INC="-I$PROJECT_DIR -I$KERNEL_INC -I$PORT_INC"
mkdir -p "$BUILD" "$OUT" "$DEST_DIR"

APP_SRC="main bsp task1_beep_sos task2_rainbow task3_keys task4_sys500_uart task5_dht11"
# 内核源码副本已针对 Cortex-M3 无 UDIV 做过补丁（见 FreeRTOS/*.c 里的 PATCH 注释）
RTOS_SRC="tasks queue list heap_4 port"

OBJS=""
"$ARMASM" --cpu Cortex-M3 -g "$PROJECT_DIR/startup_stm32f10x_hd.s" -o "$BUILD/startup.o"
OBJS="$OBJS $BUILD/startup.o"

for f in $APP_SRC; do
    "$ARMCC" --cpu Cortex-M3 --c99 -c -O2 -g $INC "$PROJECT_DIR/$f.c" -o "$BUILD/$f.o"
    OBJS="$OBJS $BUILD/$f.o"
done
for f in $RTOS_SRC; do
    "$ARMCC" --cpu Cortex-M3 --c99 -c -O2 -g $INC "$PROJECT_DIR/FreeRTOS/$f.c" -o "$BUILD/rtos_$f.o"
    OBJS="$OBJS $BUILD/rtos_$f.o"
done

"$ARMLINK" --cpu Cortex-M3 \
    --scatter "$PROJECT_DIR/stm32f103ve.sct" \
    --entry Reset_Handler \
    --map --list "$BUILD/$NAME.map" \
    -o "$BUILD/$NAME.axf" $OBJS

"$FROMELF" --i32combined --output "$OUT/$NAME.hex" "$BUILD/$NAME.axf"
DIS="$BUILD/$NAME.dis.txt"
SYM="$BUILD/$NAME.sym.txt"
AXF="$BUILD/$NAME.axf"
"$FROMELF" --text -c "$AXF" > "$DIS" 2>&1
"$FROMELF" -s "$AXF" > "$SYM"

# ---- 守门 1：Cortex-M3 无 UDIV/SDIV，出现即 HardFault ----
if grep -qE "\b(UDIV|SDIV)\b" "$DIS"; then
    echo "ERROR: 固件包含 UDIV/SDIV 指令，Cortex-M3 会 HardFault。"
    grep -nE "\b(UDIV|SDIV)\b" "$DIS"
    exit 1
fi

# ---- 守门 2：HEX 校验和 + 向量表指向本工程/内核的 ISR ----
python - "$OUT/$NAME.hex" "$SYM" "$DIS" <<'PY'
import re, sys
hex_p, sym_p, dis_p = sys.argv[1:4]
base=0; data={}; bad=0; n=0
for l in open(hex_p):
    l=l.strip()
    if not l.startswith(':'): continue
    n+=1
    b=bytes.fromhex(l[1:])
    if (sum(b[:-1])+b[-1])&0xFF: bad+=1
    a=base+((b[1]<<8)|b[2]); pl=b[4:-1]
    if b[3]==0:
        for k,v in enumerate(pl): data[a+k]=v
    elif b[3]==4: base=int.from_bytes(pl,'big')<<16
def w(addr): return int.from_bytes(bytes(data.get(addr+j,0) for j in range(4)),'little')
if bad: print('ERROR: HEX 校验错误 %d 条'%bad); sys.exit(1)
sp=w(0x08000000)
if not (0x20000000 <= sp <= 0x20010000): print('ERROR: SP 非法 0x%08X'%sp); sys.exit(1)
sym=open(sym_p).read()
def sa(name):
    m=re.search(r'^\s*\d+\s+'+re.escape(name)+r'\s+0x([0-9a-fA-F]+)',sym,re.M)
    return int(m.group(1),16) if m else None
for off,name in [(0x2c,'SVC_Handler'),(0x38,'PendSV_Handler'),(0x3c,'SysTick_Handler'),
                 (0x40+4*6,'EXTI0_IRQHandler'),(0x40+4*37,'USART1_IRQHandler'),
                 (0x40+4*40,'EXTI15_10_IRQHandler')]:
    a,v=sa(name),w(0x08000000+off)
    if a is None or a!=v:
        print('ERROR: 向量 0x%08X 未指向 %s'%(0x08000000+off,name)); sys.exit(1)
for name in ['vTaskStartScheduler','xTaskCreate','xQueueGenericCreate','xQueueGenericSendFromISR',
             'xQueueReceive','xTaskPeriodicDelay','vTaskDelay','vTaskSuspend','vTaskResume',
             'vTaskSuspendAll','xTaskResumeAll','vPortSetupTimerInterrupt','pvPortMalloc',
             'task1_beep_sos','task2_rainbow','task3_keys','task4_sys500_uart','task5_dht11',
             'mgr_led_rainbow_on','mgr_led_blink_on','mgr_led_off','mgr_beep_on','mgr_beep_off',
             'mgr_all_off','dht11_read','classroom_sample','cmd_exec','SystemInit']:
    if sa(name) is None:
        print('ERROR: 缺少符号 '+name); sys.exit(1)
dis=open(dis_p,encoding='utf-8',errors='ignore').read()
# SysTick 中断必须进入内核 tick 处理
if not re.search(r'BL\s+xTaskIncrementTick',dis):
    print('ERROR: SysTick_Handler 未调用 xTaskIncrementTick'); sys.exit(1)
print('守门通过: HEX %d 条记录 / %d 字节, SP=0x%08X, 6 个向量与全部关键符号正确'%(n,len(data),sp))
PY

# ---- 守门 3：硬件配置常量（反汇编中必须出现）----
for pat in "1193f" "0x271" "0x8c9f" "0x4650" "40012c00" "e000edfc" "e0001000" "15f900" "0xe10" "0x1680"; do
    if ! grep -qiF -- "$pat" "$DIS"; then
        echo "ERROR: 反汇编中缺少硬件常量 $pat"
        exit 1
    fi
done

# ---- 守门 4：FreeRTOS 五个任务名与用户可见文本 ----
for needed in "T1_SOS" "T2_RAINBOW" "T3_KEYS" "T4_SYS500" "T5_DHT11" \
    "STM32F103VET6  FreeRTOS 5 TASKS" "SysTick 1kHz -> LED ON 500ms/OFF 500ms" \
    "1 = LED ON   2 = LED OFF" "3 = BEEP ON  4 = BEEP OFF" "0 = ALL OFF" \
    "DHT11 OUT -> E6 / JP4 pin6 IO2 (PE6)" \
    "READY - send 1=LED ON 2=LED OFF 3=BEEP ON 4=BEEP OFF 0=ALL OFF" \
    "[CLASSROOM] TEMP: " " C   HUMI: " " %RH" \
    "DHT11 OK: OUT = E6 / JP4 pin6 IO2 (PE6)" "DHT11 OK: OUT = E4 (PE4)" \
    "DHT11 ERROR: no valid data on PE6(E6/JP4 IO2) or PE4(E4)"; do
    if ! grep -aFq "$needed" "$AXF"; then
        echo "ERROR: 固件缺少文本 '$needed'"
        exit 1
    fi
done

# ---- 守门 5：五个任务子文件确实各自被编译独立 .o 且被链接使用 ----
for f in task1_beep_sos task2_rainbow task3_keys task4_sys500_uart task5_dht11; do
    if ! grep -qE "^ +${f}$" "$DIS"; then
        echo "ERROR: 任务 $f 未出现在最终固件中"
        exit 1
    fi
done

cp -f "$OUT/$NAME.hex" "$DEST_DIR/$NAME.hex"
echo "OK: $NAME -> $DEST_DIR/$NAME.hex"
ls -lh "$DEST_DIR/$NAME.hex"
