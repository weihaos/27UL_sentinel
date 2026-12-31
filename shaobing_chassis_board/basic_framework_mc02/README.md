# 上游框架说明

当前工程的构建和测试方法见 [仓库首页](../../README.md)。以下为原框架移植说明。

## basic_framework for DM-MC02 

为基于H723VGT6主控的达妙MC02开发板移植的湖大跃鹿战队电控通用嵌入式框架。

主要改动有：修改BSP层，如设置FDCAN兼容CAN2.0标准的设置、适配M7内核的DSP库等。

目前还没适配：Flash模块和USB模块，因此在Makefile里去掉了相关编译选项。

原始仓库的Gitee链接：https://gitee.com/hnuyuelurm/basic_framework

达妙MC-02开发板资料仓库链接：https://gitee.com/kit-miao/dm-mc02
