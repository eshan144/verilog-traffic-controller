`timescale 1ns/1ps

module traffic_controller (
    input  wire       clk,
    input  wire       rst,
    input  wire       pedestrian_request_t1,
    input  wire       pedestrian_request_t2,
    input  wire       emergency_t1,
    input  wire       emergency_t2,
    output reg  [1:0] t1_light,
    output reg  [1:0] t2_light,
    output reg        t1_walk,
    output reg        t2_walk,
    output reg  [3:0] state
);

    localparam RED    = 2'b00;
    localparam YELLOW = 2'b01;
    localparam GREEN  = 2'b10;

    localparam S_T1_GREEN      = 4'd0;
    localparam S_T1_YELLOW     = 4'd1;
    localparam S_ALL_RED_TO_T2 = 4'd2;
    localparam S_T2_GREEN      = 4'd3;
    localparam S_T2_YELLOW     = 4'd4;
    localparam S_ALL_RED_TO_T1 = 4'd5;
    localparam S_PED_T1        = 4'd6;
    localparam S_PED_T2        = 4'd7;
    localparam S_EMERG_T1      = 4'd8;
    localparam S_EMERG_T2      = 4'd9;

    localparam GREEN_TIME     = 4'd5;
    localparam YELLOW_TIME    = 4'd2;
    localparam ALL_RED_TIME   = 4'd1;
    localparam WALK_TIME      = 4'd3;
    localparam EMERGENCY_TIME = 4'd4;

    reg [3:0] timer;
    reg       pending_ped_t1;
    reg       pending_ped_t2;
    reg       pending_emerg_t1;
    reg       pending_emerg_t2;
    reg [3:0] resume_state;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            state            <= S_T1_GREEN;
            timer            <= 4'd0;
            pending_ped_t1   <= 1'b0;
            pending_ped_t2   <= 1'b0;
            pending_emerg_t1 <= 1'b0;
            pending_emerg_t2 <= 1'b0;
            resume_state     <= S_T1_GREEN;
        end else begin
            if (pedestrian_request_t1)
                pending_ped_t1 <= 1'b1;
            if (pedestrian_request_t2)
                pending_ped_t2 <= 1'b1;
            if (emergency_t1)
                pending_emerg_t1 <= 1'b1;
            if (emergency_t2)
                pending_emerg_t2 <= 1'b1;

            case (state)
                S_T1_GREEN: begin
                    if (pending_emerg_t2 || emergency_t2) begin
                        state <= S_ALL_RED_TO_T2;
                        resume_state <= S_EMERG_T2;
                        timer <= 4'd0;
                    end else if (pending_emerg_t1 || emergency_t1) begin
                        state <= S_EMERG_T1;
                        pending_emerg_t1 <= 1'b0;
                        timer <= 4'd0;
                    end else if (timer == GREEN_TIME - 1'b1) begin
                        state <= S_T1_YELLOW;
                        timer <= 4'd0;
                    end else begin
                        timer <= timer + 1'b1;
                    end
                end

                S_T1_YELLOW: begin
                    if (timer == YELLOW_TIME - 1'b1) begin
                        if (pending_emerg_t2 || emergency_t2) begin
                            state <= S_ALL_RED_TO_T2;
                            resume_state <= S_EMERG_T2;
                        end else if (pending_ped_t1) begin
                            state <= S_PED_T1;
                            pending_ped_t1 <= 1'b0;
                        end else begin
                            state <= S_ALL_RED_TO_T2;
                            resume_state <= S_T2_GREEN;
                        end
                        timer <= 4'd0;
                    end else begin
                        timer <= timer + 1'b1;
                    end
                end

                S_ALL_RED_TO_T2: begin
                    if (timer == ALL_RED_TIME - 1'b1) begin
                        state <= resume_state;
                        if (resume_state == S_EMERG_T2)
                            pending_emerg_t2 <= 1'b0;
                        timer <= 4'd0;
                    end else begin
                        timer <= timer + 1'b1;
                    end
                end

                S_T2_GREEN: begin
                    if (pending_emerg_t1 || emergency_t1) begin
                        state <= S_ALL_RED_TO_T1;
                        resume_state <= S_EMERG_T1;
                        timer <= 4'd0;
                    end else if (pending_emerg_t2 || emergency_t2) begin
                        state <= S_EMERG_T2;
                        pending_emerg_t2 <= 1'b0;
                        timer <= 4'd0;
                    end else if (timer == GREEN_TIME - 1'b1) begin
                        state <= S_T2_YELLOW;
                        timer <= 4'd0;
                    end else begin
                        timer <= timer + 1'b1;
                    end
                end

                S_T2_YELLOW: begin
                    if (timer == YELLOW_TIME - 1'b1) begin
                        if (pending_emerg_t1 || emergency_t1) begin
                            state <= S_ALL_RED_TO_T1;
                            resume_state <= S_EMERG_T1;
                        end else if (pending_ped_t2) begin
                            state <= S_PED_T2;
                            pending_ped_t2 <= 1'b0;
                        end else begin
                            state <= S_ALL_RED_TO_T1;
                            resume_state <= S_T1_GREEN;
                        end
                        timer <= 4'd0;
                    end else begin
                        timer <= timer + 1'b1;
                    end
                end

                S_ALL_RED_TO_T1: begin
                    if (timer == ALL_RED_TIME - 1'b1) begin
                        state <= resume_state;
                        if (resume_state == S_EMERG_T1)
                            pending_emerg_t1 <= 1'b0;
                        timer <= 4'd0;
                    end else begin
                        timer <= timer + 1'b1;
                    end
                end

                S_PED_T1: begin
                    if (pending_emerg_t1 || emergency_t1) begin
                        state <= S_EMERG_T1;
                        pending_emerg_t1 <= 1'b0;
                        timer <= 4'd0;
                    end else if (pending_emerg_t2 || emergency_t2) begin
                        state <= S_ALL_RED_TO_T2;
                        resume_state <= S_EMERG_T2;
                        timer <= 4'd0;
                    end else if (timer == WALK_TIME - 1'b1) begin
                        state <= S_ALL_RED_TO_T2;
                        resume_state <= S_T2_GREEN;
                        timer <= 4'd0;
                    end else begin
                        timer <= timer + 1'b1;
                    end
                end

                S_PED_T2: begin
                    if (pending_emerg_t2 || emergency_t2) begin
                        state <= S_EMERG_T2;
                        pending_emerg_t2 <= 1'b0;
                        timer <= 4'd0;
                    end else if (pending_emerg_t1 || emergency_t1) begin
                        state <= S_ALL_RED_TO_T1;
                        resume_state <= S_EMERG_T1;
                        timer <= 4'd0;
                    end else if (timer == WALK_TIME - 1'b1) begin
                        state <= S_ALL_RED_TO_T1;
                        resume_state <= S_T1_GREEN;
                        timer <= 4'd0;
                    end else begin
                        timer <= timer + 1'b1;
                    end
                end

                S_EMERG_T1: begin
                    if (timer == EMERGENCY_TIME - 1'b1) begin
                        state <= S_T1_YELLOW;
                        timer <= 4'd0;
                    end else begin
                        timer <= timer + 1'b1;
                    end
                end

                S_EMERG_T2: begin
                    if (timer == EMERGENCY_TIME - 1'b1) begin
                        state <= S_T2_YELLOW;
                        timer <= 4'd0;
                    end else begin
                        timer <= timer + 1'b1;
                    end
                end

                default: begin
                    state <= S_T1_GREEN;
                    timer <= 4'd0;
                end
            endcase
        end
    end

    always @(*) begin
        t1_light = RED;
        t2_light = RED;
        t1_walk  = 1'b0;
        t2_walk  = 1'b0;

        case (state)
            S_T1_GREEN, S_EMERG_T1: begin
                t1_light = GREEN;
                t2_light = RED;
            end

            S_T1_YELLOW: begin
                t1_light = YELLOW;
                t2_light = RED;
            end

            S_T2_GREEN, S_EMERG_T2: begin
                t1_light = RED;
                t2_light = GREEN;
            end

            S_T2_YELLOW: begin
                t1_light = RED;
                t2_light = YELLOW;
            end

            S_PED_T1: begin
                t1_light = RED;
                t2_light = RED;
                t1_walk  = 1'b1;
            end

            S_PED_T2: begin
                t1_light = RED;
                t2_light = RED;
                t2_walk  = 1'b1;
            end

            default: begin
                t1_light = RED;
                t2_light = RED;
            end
        endcase
    end

endmodule
