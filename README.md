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
