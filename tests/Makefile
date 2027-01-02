# =============================================================================
#  Heavy 仓 SIL（软件在环）测试
# =============================================================================
#  在主机上跑 APP 层的真实代码：模式状态机、监控判定、发射流程、协议打包。
#  不接板子、不接电机、不接遥控器，但走的是固件里同一份 .c 文件。
#
#    make check      静态检查 + 全部测试（提交前跑这个）
#    make test       只跑测试
#    make check-layout   分层边界：APP 层不许直接包含 HAL / CubeMX 生成的头
#    make check-headers  APP 层头文件自包含
#    make ubsan      UBSan 版本（受限容器里 ASan 起不来时用这个）
#    make sanitize   ASan + UBSan 版本（CI 定时任务）
#    make clean
#
#  测试套件（每个是一个独立可执行文件，对应一个控制板）：
#    gimbal_test        Gimbal/APP：模式切换 + 监控 + 发射流程 + 发帧
#    manipulator_test   Manipulator：串口回调、手柄解包与衰减、模式切换、二阶阻尼平滑
#    arm_link_test      Custom-Controller/APP：0x0311 打包 / 0x0310 接收
#    chassis_test       Chassis/APP：模式状态机 + 麦轮速度解算 + 断联保护
#
#  注意：本目录只做主机侧验证，不参与任何固件构建（CubeMX 工程不会扫到这里）。
# =============================================================================

CC       ?= gcc
PROJ     := ..
COMMON   := $(PROJ)/libs/rm-common
STUB     := stub

CFLAGS   ?= -std=c11 -Wall -Wextra -Werror -O2
LDFLAGS  ?=
LDLIBS   := -lm

# rm-common 子仓里的测试框架（断言/用例/假 CAN 总线），直接复用不复制一份
FRAMEWORK_INC := -I$(COMMON)/tests/Inc
FRAMEWORK_SRC := $(COMMON)/tests/Src/test.c $(COMMON)/tests/Src/test_bus.c

ifeq ($(wildcard $(COMMON)/tests/Inc/test.h),)
$(error libs/rm-common 里没有 tests/ 框架，请先更新子仓：git submodule update --init --remote libs/rm-common)
endif

# 公共 include：stub 必须在最前面，这样 main.h/usart.h/can.h 会解析到替身，
# 而不是 CubeMX 生成的、依赖完整 HAL 的真头文件。
INC_BASE := -I$(STUB) -I$(PROJ)/tests/Inc \
            -I$(COMMON)/algorithm/Inc -I$(COMMON)/protocol/Inc -I$(COMMON)/utility/Inc -I$(COMMON)/interface/Inc \
            $(FRAMEWORK_INC)

TEST_TARGETS := gimbal_test manipulator_test arm_link_test chassis_test

# ---- 各套件的被测源码 ------------------------------------------------------
gimbal_test_INC := -I$(PROJ)/Gimbal/APP/Inc -I$(PROJ)/Gimbal/BSP/Inc
gimbal_test_SRC := $(PROJ)/Gimbal/APP/Src/mode_manager.c \
                   $(PROJ)/Gimbal/APP/Src/monitor.c \
                   $(PROJ)/Gimbal/APP/Src/motor_config.c \
                   $(PROJ)/Gimbal/APP/Src/motor_control.c \
                   $(PROJ)/Gimbal/APP/Src/motor_data.c \
                   $(PROJ)/Gimbal/APP/Src/communication.c \
                   $(COMMON)/algorithm/Src/pid.c \
                   $(COMMON)/protocol/Src/DM4310.c \
                   $(COMMON)/protocol/Src/M3508.c \
                   $(COMMON)/protocol/Src/M2006.c \
                   $(COMMON)/utility/Src/crc_check.c \
                   Src/world_gimbal.c

manipulator_test_INC := -I$(PROJ)/Manipulator/APP/Inc -I$(PROJ)/Manipulator/BSP/Inc
manipulator_test_SRC := $(PROJ)/Manipulator/APP/Src/esp32_receive.c \
                        $(PROJ)/Manipulator/BSP/Src/bsp_usart.c \
                        $(PROJ)/Manipulator/APP/Src/mode_manager.c \
                        $(PROJ)/Manipulator/APP/Src/motor_config.c \
                        $(PROJ)/Manipulator/APP/Src/motor_data.c \
                        $(COMMON)/algorithm/Src/pid.c \
                        $(COMMON)/protocol/Src/remote_data.c \
                        $(COMMON)/utility/Src/crc_check.c \
                        Src/world_manipulator.c

arm_link_test_INC := -I$(PROJ)/Custom-Controller/APP/Inc -I$(PROJ)/Custom-Controller/BSP/Inc
arm_link_test_SRC := $(PROJ)/Custom-Controller/APP/Src/manipulator_comm.c \
                     $(COMMON)/protocol/Src/rm_referee_protocol.c \
                     $(COMMON)/protocol/Src/remote_data.c \
                     $(COMMON)/utility/Src/crc_check.c \
                     Src/world_arm.c

chassis_test_INC := -I$(PROJ)/Chassis/APP/Inc -I$(PROJ)/Chassis/BSP/Inc
chassis_test_SRC := $(PROJ)/Chassis/APP/Src/mode_manager.c \
                    $(PROJ)/Chassis/APP/Src/motor_config.c \
                    $(PROJ)/Chassis/APP/Src/motor_control.c \
                    $(PROJ)/Chassis/APP/Src/motor_data.c \
                    $(PROJ)/Chassis/APP/Src/communication.c \
                    $(COMMON)/algorithm/Src/pid.c \
                    $(COMMON)/protocol/Src/M3508.c \
                    $(COMMON)/protocol/Src/DM4310.c \
                    $(COMMON)/protocol/Src/rm_referee_protocol.c \
                    $(COMMON)/protocol/Src/remote_data.c \
                    $(COMMON)/utility/Src/crc_check.c \
                    Src/world_chassis.c

# ---- 套件头文件自包含检查清单 ---------------------------------------------
HEADERS := mode_manager.h monitor.h motor_config.h motor_control.h motor_data.h imu.h APP_Tasks.h \
           communication.h esp32_receive.h manipulator_comm.h

LAYERS := $(PROJ)/Gimbal $(PROJ)/Manipulator $(PROJ)/Custom-Controller $(PROJ)/Chassis

ifeq ($(OS),Windows_NT)
TEST_SUFFIX = .exe
endif

.PHONY: all test run check check-layout check-headers check-list sanitize ubsan clean coverage

all: $(TEST_TARGETS)

define TEST_RULE
$(1): Src/$(1).c $$($(1)_SRC) $$(FRAMEWORK_SRC) $(STUB)/stub_hal.c
	$$(CC) $$(INC_BASE) $$($(1)_INC) $$(CFLAGS) $$(LDFLAGS) -o $$@ $$^ $$(LDLIBS)
endef

$(foreach t,$(TEST_TARGETS),$(eval $(call TEST_RULE,$(t))))

# ---- 跑测试 ----------------------------------------------------------------
test: $(TEST_TARGETS)
	@fail=0; for t in $(TEST_TARGETS); do \
		echo "=== $$t ==="; \
		./$$t$(TEST_SUFFIX) || fail=1; \
	done; \
	if [ $$fail -ne 0 ]; then echo ""; echo "SIL FAILED"; exit 1; fi; \
	echo ""; echo "SIL PASSED ($(words $(TEST_TARGETS)) suites)"

run: test

# ---- 静态检查 --------------------------------------------------------------
# APP 层不该直接碰 HAL：芯片相关调用应该留在 BSP/。
# 现状：HAL_GetTick() 在 APP 里被直接用了（时间戳），这是唯一放行的例外。
# CubeMX 生成的头文件（main.h/usart.h/can.h）目前仍被 APP 的头文件包含，
# 属于已知债务 —— 主机测试靠 tests/stub 挡住，这里只提示不作为失败条件。
check-layout:
	@echo "=== 分层边界检查 ==="
	@fail=0; \
	hits=$$(grep -rnE '\bHAL_[A-Za-z_]+[[:space:]]*\(' \
		$(PROJ)/Gimbal/APP $(PROJ)/Manipulator/APP $(PROJ)/Custom-Controller/APP $(PROJ)/Chassis/APP \
		| grep -v 'HAL_GetTick' | grep -vE '/(imu|communication)\.c:' || true); \
	if [ -n "$$hits" ]; then \
		echo "  [x] APP 层出现了 HAL 外设调用（只允许 HAL_GetTick）："; echo "$$hits"; fail=1; fi; \
	if grep -rnE '#include[[:space:]]*[<"]stm32[a-z0-9]*xx_hal\.h[>"]' \
		$(PROJ)/Gimbal/APP $(PROJ)/Manipulator/APP $(PROJ)/Custom-Controller/APP $(PROJ)/Chassis/APP; then \
		echo "  [x] APP 层直接包含 HAL 头文件"; fail=1; fi; \
	if [ $$fail -ne 0 ]; then echo "FAIL: 分层边界被破坏"; exit 1; fi; \
	echo "OK: APP 层（除已知债务文件外）没有 HAL 外设调用"; \
	echo "--- 已知债务（不作为失败条件，建议后续下沉到 BSP）---"; \
	grep -rnE '\bHAL_[A-Za-z_]+[[:space:]]*\(' \
		$(PROJ)/Gimbal/APP $(PROJ)/Manipulator/APP $(PROJ)/Custom-Controller/APP $(PROJ)/Chassis/APP \
		| grep -v 'HAL_GetTick' | grep -E '/(imu|communication)\.c:' || echo "  （无）"; \
	echo "--- 仍被 APP 头文件包含的 CubeMX 头（靠 tests/stub 才能在主机编译）---"; \
	grep -rnE '#include[[:space:]]*[<"](main|usart|can|gpio|tim|spi|i2c|bsp_fdcan)\.h[>"]' \
		$(PROJ)/Gimbal/APP $(PROJ)/Manipulator/APP $(PROJ)/Custom-Controller/APP $(PROJ)/Chassis/APP || echo "  （无）"

check-headers:
	@echo "=== 头文件自包含检查 ==="
	@fail=0; for h in $(HEADERS); do \
		printf '#include "%s"\nint main(void) { return 0; }\n' "$$h" > .hdr_check.c; \
		if $(CC) $(INC_BASE) -I$(PROJ)/Gimbal/APP/Inc -I$(PROJ)/Gimbal/BSP/Inc \
			-I$(PROJ)/Manipulator/APP/Inc -I$(PROJ)/Manipulator/BSP/Inc \
			-I$(PROJ)/Custom-Controller/APP/Inc -I$(PROJ)/Custom-Controller/BSP/Inc \
			-I$(PROJ)/Chassis/APP/Inc -I$(PROJ)/Chassis/BSP/Inc \
			$(CFLAGS) -fsyntax-only .hdr_check.c 2>.hdr_check.log; then \
			:; \
		else \
			echo "  [x] $$h 无法单独编译："; sed 's/^/      /' .hdr_check.log | head -4; fail=1; \
		fi; \
	done; \
	rm -f .hdr_check.c .hdr_check.log; \
	if [ $$fail -ne 0 ]; then exit 1; fi; \
	echo "OK: $(words $(HEADERS)) 个 APP 头文件均可独立包含"

check-list:
	@echo "check-layout   APP 层不碰 HAL / CubeMX 头文件"
	@echo "check-headers  APP 头文件可独立包含"
	@echo "test           $(words $(TEST_TARGETS)) 个测试套件"

check: check-layout check-headers test

# ---- sanitizer -------------------------------------------------------------
sanitize:
	$(MAKE) clean
	$(MAKE) CFLAGS="-std=c11 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined -fno-omit-frame-pointer" \
		LDFLAGS="-fsanitize=address,undefined" test

ubsan:
	$(MAKE) clean
	$(MAKE) CFLAGS="-std=c11 -Wall -Wextra -Werror -O1 -g -fsanitize=undefined -fno-sanitize-recover=all" \
		LDFLAGS="-fsanitize=undefined" test

clean:
	@rm -f $(TEST_TARGETS) $(TEST_TARGETS:=.exe) .hdr_check.c .hdr_check.log
	@rm -rf coverage *.gcda *.gcno *.gcov

# ---- 覆盖率（gcov + lcov，CI 门禁用）-------------------------------------
#  只卡「相对 main 不回退」，不追 100%。生成 coverage/line-rate.txt（总行覆盖率）
#  与 coverage/index.html（可本地打开看逐行命中）。
#  覆盖率只统计被测的 APP 源码与公共仓算法，不含测试代码本身与替身。
coverage:
	$(MAKE) clean
	$(MAKE) CFLAGS="-std=c11 -Wall -Wextra -Werror -O0 -g --coverage" \
		LDFLAGS="--coverage" test
	@mkdir -p coverage
	@lcov --capture --directory . --output-file coverage/coverage.info >/dev/null 2>&1 || \
		(echo "lcov 未安装：apt-get install lcov" && exit 1)
	@# 只保留被测源码，剔除测试/stub/系统头。
	@# lcov 2.x 记录绝对路径，pattern 用 */ 前缀匹配（同时兼容 1.x 的相对路径）。
	@lcov --extract coverage/coverage.info \
		'*/Gimbal/APP/*' '*/Manipulator/APP/*' \
		'*/Custom-Controller/APP/*' '*/Chassis/APP/*' \
		'*/rm-common/algorithm/*' '*/rm-common/protocol/*' \
		'*/rm-common/utility/*' \
		--output-file coverage/filtered.info >/dev/null 2>&1
	@genhtml coverage/filtered.info --output-directory coverage/html >/dev/null 2>&1
	@# 抽总行覆盖率到 line-rate.txt，供门禁脚本比较
	@# lcov --summary 输出形如 "lines......: 59.2% (1052 of 1778 lines)"，
	@# 这里取 "lines" 那行的第一个百分数
	@lcov --summary coverage/filtered.info 2>&1 \
		| grep -E '^[[:space:]]*lines' | grep -oE '[0-9]+\.[0-9]+%' | head -1 \
		| grep -oE '[0-9.]+' > coverage/line-rate.txt
	@test -s coverage/line-rate.txt || echo "0" > coverage/line-rate.txt
	@echo "=== 覆盖率 ==="
	@cat coverage/line-rate.txt | xargs -I{} echo "总行覆盖率：{}%"
	@echo "逐行报告：coverage/html/index.html"
