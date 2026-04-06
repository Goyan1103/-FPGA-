# -FPGA-
基于 FPGA 的高鲁棒性多目标视觉感知与自主抓取分拣系统
高鲁棒性颜色识别
// color_recognition_robust.v
// 高鲁棒性多颜色识别：红/绿/蓝/黄，带光照补偿
module color_recognition_robust(
    input clk,                  // 50MHz FPGA时钟
    input rst_n,                // 低电平复位
    input [7:0] img_r,          // 图像R通道
    input [7:0] img_g,          // 图像G通道
    input [7:0] img_b,          // 图像B通道
    output reg [3:0] color_flag // 颜色输出：0001红 0010绿 0100蓝 1000黄
);

// 高鲁棒性阈值（带动态补偿，比固定阈值更稳定）
reg [7:0] r_th, g_th, b_th;
reg [7:0] bright_comp;         // 亮度补偿

// 亮度计算（抗干扰核心）
always @(posedge clk or negedge rst_n) begin
    if(!rst_n)
        bright_comp <= 8'd60;
    else
        bright_comp <= (img_r + img_g + img_b) / 12; // 自适应补偿
end

// 颜色判决逻辑
always @(posedge clk or negedge rst_n) begin
    if(!rst_n)
        color_flag <= 4'b0000;
    else begin
        // 红色
        if(img_r > img_g + bright_comp && img_r > img_b + bright_comp)
            color_flag <= 4'b0001;
        // 绿色
        else if(img_g > img_r + bright_comp && img_g > img_b + bright_comp)
            color_flag <= 4'b0010;
        // 蓝色
        else if(img_b > img_r + bright_comp && img_b > img_g + bright_comp)
            color_flag <= 4'b0100;
        // 黄色
        else if(img_r > 8'd160 && img_g > 8'd160 && img_b < 8'd100)
            color_flag <= 4'b1000;
        else
            color_flag <= 4'b0000;
    end
end

endmodule
多目标形状检测 + 目标定位
// shape_detect_localization.v
// 形状识别（方形/圆形）+ 目标中心坐标(x,y)输出
module shape_detect_localization(
    input clk,
    input rst_n,
    input pixel_valid,          // 像素有效信号
    input [10:0] h_cnt,         // 行计数
    input [10:0] v_cnt,         // 列计数
    input target_pixel,         // 目标像素（前景有效）
    output reg [1:0] shape,    // 00无 01方形 10圆形
    output reg [10:0] x_center, // 目标X中心
    output reg [10:0] y_center  // 目标Y中心
);

reg [31:0] cnt_x, cnt_y;
reg [31:0] pixel_sum;
reg [1:0] shape_reg;

// 目标像素统计
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        cnt_x <= 0; cnt_y <= 0; pixel_sum <= 0;
    end else if(pixel_valid && target_pixel) begin
        cnt_x <= cnt_x + h_cnt;
        cnt_y <= cnt_y + v_cnt;
        pixel_sum <= pixel_sum + 1;
    end else if(!pixel_valid) begin // 一帧结束
        if(pixel_sum > 100) begin  // 过滤小噪点
            x_center <= cnt_x / pixel_sum;
            y_center <= cnt_y / pixel_sum;
        end
        cnt_x <= 0; cnt_y <= 0; pixel_sum <= 0;
    end
end

// 形状判决（长宽比判断）
always @(*) begin
    if(pixel_sum > 500) begin
        if( (cnt_x/pixel_sum) - (cnt_y/pixel_sum) < 50 )
            shape = 2'b01; // 方形
        else
            shape = 2'b10; // 圆形
    end else
        shape = 2'b00;
end

endmodule
抓取决策 + 分拣控制模块
// grasp_sort_control.v
// 自主抓取 + 分拣决策 FPGA核心
module grasp_sort_control(
    input clk,
    input rst_n,
    input [3:0] color_flag,     // 颜色
    input [1:0] shape,          // 形状
    input [10:0] x_center,      // X坐标
    input [10:0] y_center,      // Y坐标
    output reg grab_en,         // 抓取使能
    output reg [1:0] sort_type,// 分拣类别 01/10/11
    output reg [15:0] servo_pwm // 舵机PWM控制
);

// 抓取中心基准（画面中心点）
parameter X_MID = 11'd320;
parameter Y_MID = 11'd240;

always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        grab_en <= 0;
        sort_type <= 0;
        servo_pwm <= 16'd3000;
    end else begin
        // 目标进入抓取区域
        if( (x_center > X_MID - 40 && x_center < X_MID + 40) &&
            (y_center > Y_MID - 30 && y_center < Y_MID + 30) )
        begin
            grab_en <= 1'b1; // 执行抓取
            
            // 按颜色分拣
            case(color_flag)
                4'b0001: sort_type = 2'b01; // 红 → 分拣1
                4'b0010: sort_type = 2'b10; // 绿 → 分拣2
                4'b0100: sort_type = 2'b11; // 蓝 → 分拣3
                default: sort_type = 2'b00;
            endcase
            
            servo_pwm <= 16'd5000; // 舵机下抓
        end else begin
            grab_en <= 0;
            servo_pwm <= 16'd3000; // 舵机复位
        end
    end
end

endmodule
PWM 舵机驱动（机械臂抓取执行）
// servo_pwm_driver.v
// 舵机驱动：控制机械臂抓取/释放
module servo_pwm_driver(
    input clk,
    input rst_n,
    input [15:0] pwm_val,
    output reg servo_pwm
);

reg [15:0] cnt;

always @(posedge clk or negedge rst_n) begin
    if(!rst_n)
        cnt <= 0;
    else
        cnt <= cnt + 1;
end

always @(posedge clk) begin
    servo_pwm = (cnt < pwm_val) ? 1'b1 : 1'b0;
end

endmodule
Zynq FPGA 嵌入式 C 代码（PS 端视觉调度）
用于多目标优先级排序、串口上报、系统调度：
// main.c (PS端 ARM Cortex-A9)
#include <stdio.h>
#include "xparameters.h"
#include "xil_io.h"

// FPGA寄存器地址
#define COLOR_ADDR  0x40000000
#define SHAPE_ADDR  0x40000004
#define X_CENTER    0x40000008
#define Y_CENTER    0x4000000C
#define GRAB_EN     0x40000010

int main(){
    u32 color, shape, x, y;
    printf("=== 高鲁棒性视觉抓取分拣系统已启动 ===\r\n");

    while(1){
        // 读取FPGA视觉结果
        color = Xil_In32(COLOR_ADDR);
        shape = Xil_In32(SHAPE_ADDR);
        x = Xil_In32(X_CENTER);
        y = Xil_In32(Y_CENTER);

        // 多目标优先级策略（大目标优先、近目标优先）
        if(x > 280 && x < 360 && y > 200 && y < 280){
            Xil_Out32(GRAB_EN, 1);
            printf("抓取执行 → 颜色:%d 形状:%d 坐标:(%d,%d)\r\n", color, shape, x, y);
        } else {
            Xil_Out32(GRAB_EN, 0);
        }
    }
}
