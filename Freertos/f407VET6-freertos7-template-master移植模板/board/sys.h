/*
 * 立创开发板软硬件资料与相关扩展板软硬件资料官网全部开源
 * 开发板官网：www.lckfb.com
 * 技术支持常驻论坛，任何技术问题欢迎随时交流学习
 * 立创论坛：club.szlcsc.com
 * 关注bilibili账号：【立创开发板】，掌握我们的最新动态！
 * 不靠卖板赚钱，以培养中国工程师为己任
 * 
 
 Change Logs:
 * Date           Author       Notes
 * 2024-03-07     LCKFB-LP    first version
 */
 
#ifndef __SYS_H__
#define __SYS_H__

#include "stm32f4xx.h"

// 位带操作的宏定义，直接使用您提供的BIT_ADDR宏
#define BIT_ADDR(byte_offset,bitnum)  (volatile unsigned long*)(0x42000000 + (byte_offset * 32) + (bitnum * 4))

// 计算GPIOB寄存器的位带别名区地址
#define GPIOA_OCTL_OFFSET ((GPIOA_BASE + 0x14) - 0x40000000)
#define GPIOB_OCTL_OFFSET ((GPIOB_BASE + 0x14) - 0x40000000)
#define GPIOC_OCTL_OFFSET ((GPIOC_BASE + 0x14) - 0x40000000)
#define GPIOD_OCTL_OFFSET ((GPIOD_BASE + 0x14) - 0x40000000)
#define GPIOE_OCTL_OFFSET ((GPIOE_BASE + 0x14) - 0x40000000)
#define GPIOF_OCTL_OFFSET ((GPIOF_BASE + 0x14) - 0x40000000)
#define GPIOG_OCTL_OFFSET ((GPIOG_BASE + 0x14) - 0x40000000)

#define GPIOA_ISTAT_OFFSET ((GPIOA_BASE + 0x10) - 0x40000000)
#define GPIOB_ISTAT_OFFSET ((GPIOB_BASE + 0x10) - 0x40000000)
#define GPIOC_ISTAT_OFFSET ((GPIOC_BASE + 0x10) - 0x40000000)
#define GPIOD_ISTAT_OFFSET ((GPIOD_BASE + 0x10) - 0x40000000)
#define GPIOE_ISTAT_OFFSET ((GPIOE_BASE + 0x10) - 0x40000000)
#define GPIOF_ISTAT_OFFSET ((GPIOF_BASE + 0x10) - 0x40000000)
#define GPIOG_ISTAT_OFFSET ((GPIOG_BASE + 0x10) - 0x40000000)


// 定义输出和输入宏
#define PAin(n)     *(BIT_ADDR(GPIOA_ISTAT_OFFSET,n))   // PA输入
#define PBin(n)     *(BIT_ADDR(GPIOB_ISTAT_OFFSET,n))   // PB输入
#define PCin(n)     *(BIT_ADDR(GPIOC_ISTAT_OFFSET,n))   // PC输入
#define PDin(n)     *(BIT_ADDR(GPIOD_ISTAT_OFFSET,n))   // PD输入
#define PEin(n)     *(BIT_ADDR(GPIOE_ISTAT_OFFSET,n))   // PE输入
#define PFin(n)     *(BIT_ADDR(GPIOF_ISTAT_OFFSET,n))   // PF输入
#define PGin(n)     *(BIT_ADDR(GPIOG_ISTAT_OFFSET,n))   // PG输入

#define PAout(n)    *(BIT_ADDR(GPIOA_OCTL_OFFSET,n))    // PA输出
#define PBout(n)    *(BIT_ADDR(GPIOB_OCTL_OFFSET,n))    // PB输出
#define PCout(n)    *(BIT_ADDR(GPIOC_OCTL_OFFSET,n))    // PC输出
#define PDout(n)    *(BIT_ADDR(GPIOD_OCTL_OFFSET,n))    // PD输出
#define PEout(n)    *(BIT_ADDR(GPIOE_OCTL_OFFSET,n))    // PE输出
#define PFout(n)    *(BIT_ADDR(GPIOF_OCTL_OFFSET,n))    // PF输出
#define PGout(n)    *(BIT_ADDR(GPIOG_OCTL_OFFSET,n))    // PG输出

#endif
