ifeq ($(PARAM_FILE), )
    PARAM_FILE:=../Makefile.param
    include $(PARAM_FILE)
endif

target=$(shell ls -d */ | sed "s;/;;g" | grep -v "common\|aisr\|avs\|mcf\|PHOTO\|heif\|hnr\|uvc\|scene_auto\|svc_rate_auto\|hy_s0603\|pqtool")

target_clean=$(addsuffix _clean,$(target))

.PHONY:clean all common common_clean $(target) $(target_clean)

all:$(target)
	@echo "~~~~~~~~~~~~~~Build All Sample SUCCESS~~~~~~~~~~~~~~"
clean:$(target_clean) common_clean
	@echo "~~~~~~~~~~~~~~Clean All Sample SUCCESS~~~~~~~~~~~~~~"

common:
	@echo "~~~~~~~~~~Start build $@~~~~~~~~~~"
	@cd common && make
common_clean:
	@echo "~~~~~~~~~~Start clean $(subst _clean,,$@)~~~~~~~~~~"
	@cd common && make clean

iniparser:
	@echo "~~~~~~~~~~Start build $@~~~~~~~~~~"
	@cd $(OPEN_SOURCE_PATH)/iniparser && make
iniparser_clean:
	@echo "~~~~~~~~~~Start clean $(subst _clean,,$@)~~~~~~~~~~"
	@cd $(OPEN_SOURCE_PATH)/iniparser && make clean

# sensor lib dirs produce libsns_*.a linked by every sample, build them first
sensor_lib_dirs=ov5647 sc4336 sony_imx219
target_rest=$(filter-out $(sensor_lib_dirs),$(target))

$(sensor_lib_dirs):common
	@echo "~~~~~~~~~~Start build $@~~~~~~~~~~"
	@cd $@ && make
$(target_rest):common $(sensor_lib_dirs)
	@echo "~~~~~~~~~~Start build $@~~~~~~~~~~"
	@cd $@ && make
$(target_clean):
	@echo "~~~~~~~~~~Start clean $(subst _clean,,$@)~~~~~~~~~~"
	@cd $(subst _clean,,$@) && make clean
