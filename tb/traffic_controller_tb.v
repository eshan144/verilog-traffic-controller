`timescale 1ns/1ps

module traffic_controller_tb;
    reg clk;
    reg rst;
    reg pedestrian_request_t1;
    reg pedestrian_request_t2;
    reg emergency_t1;
    reg emergency_t2;

    wire [1:0] t1_light;
    wire [1:0] t2_light;
    wire       t1_walk;
    wire       t2_walk;
    wire [3:0] state;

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

    integer errors;

    traffic_controller dut (
        .clk(clk),
        .rst(rst),
        .pedestrian_request_t1(pedestrian_request_t1),
        .pedestrian_request_t2(pedestrian_request_t2),
        .emergency_t1(emergency_t1),
        .emergency_t2(emergency_t2),
        .t1_light(t1_light),
        .t2_light(t2_light),
        .t1_walk(t1_walk),
        .t2_walk(t2_walk),
        .state(state)
    );

    initial begin
        clk = 1'b0;
        forever #5 clk = ~clk;
    end

    task check;
        input condition;
        input [255:0] message;
        begin
            if (!condition) begin
                errors = errors + 1;
                $display("FAIL at %0t: %0s", $time, message);
            end
        end
    endtask

    task settle_outputs;
        begin
            #1;
        end
    endtask

    task pulse_ped_t1;
        begin
            @(negedge clk);
            pedestrian_request_t1 = 1'b1;
            @(negedge clk);
            pedestrian_request_t1 = 1'b0;
        end
    endtask

    task pulse_ped_t2;
        begin
            @(negedge clk);
            pedestrian_request_t2 = 1'b1;
            @(negedge clk);
            pedestrian_request_t2 = 1'b0;
        end
    endtask

    task pulse_emerg_t1;
        begin
            @(negedge clk);
            emergency_t1 = 1'b1;
            @(negedge clk);
            emergency_t1 = 1'b0;
        end
    endtask

    task pulse_emerg_t2;
        begin
            @(negedge clk);
            emergency_t2 = 1'b1;
            @(negedge clk);
            emergency_t2 = 1'b0;
        end
    endtask

    always @(posedge clk) begin
        if (!rst) begin
            check(!(t1_light == GREEN && t2_light == GREEN),
                  "T1 and T2 must never be green together");
            check(!((t1_walk || t2_walk) && (t1_light == GREEN || t2_light == GREEN)),
                  "walk signal must only be active during an all-red traffic phase");
        end
    end

    initial begin
        $dumpfile("docs/waveforms/traffic_controller.vcd");
        $dumpvars(0, traffic_controller_tb);

        errors = 0;
        rst = 1'b1;
        pedestrian_request_t1 = 1'b0;
        pedestrian_request_t2 = 1'b0;
        emergency_t1 = 1'b0;
        emergency_t2 = 1'b0;

        repeat (2) @(posedge clk);
        rst = 1'b0;

        $display("Test 1: normal FSM sequence");
        @(posedge clk);
        settle_outputs();
        check(state == S_T1_GREEN && t1_light == GREEN && t2_light == RED,
              "reset should start with T1 green and T2 red");
        wait (state == S_T1_YELLOW);
        settle_outputs();
        check(t1_light == YELLOW && t2_light == RED,
              "T1 green should transition through T1 yellow");
        wait (state == S_ALL_RED_TO_T2);
        settle_outputs();
        check(t1_light == RED && t2_light == RED,
              "transition to T2 should include all-red clearance");
        wait (state == S_T2_GREEN);
        settle_outputs();
        check(t1_light == RED && t2_light == GREEN,
              "T2 should receive green after all-red clearance");
        wait (state == S_T2_YELLOW);
        settle_outputs();
        check(t1_light == RED && t2_light == YELLOW,
              "T2 green should transition through T2 yellow");
        wait (state == S_ALL_RED_TO_T1);
        settle_outputs();
        check(t1_light == RED && t2_light == RED,
              "transition to T1 should include all-red clearance");
        wait (state == S_T1_GREEN);

        $display("Test 2: pedestrian request on T1");
        pulse_ped_t1();
        wait (state == S_PED_T1);
        settle_outputs();
        check(t1_light == RED && t2_light == RED && t1_walk,
              "T1 pedestrian request should be served in an all-red walk phase");
        wait (state == S_T2_GREEN);
        settle_outputs();
        check(t2_light == GREEN,
              "controller should resume vehicle sequence after T1 walk phase");

        $display("Test 3: pedestrian request on T2");
        pulse_ped_t2();
        wait (state == S_PED_T2);
        settle_outputs();
        check(t1_light == RED && t2_light == RED && t2_walk,
              "T2 pedestrian request should be served in an all-red walk phase");
        wait (state == S_T1_GREEN);
        settle_outputs();
        check(t1_light == GREEN,
              "controller should resume vehicle sequence after T2 walk phase");

        $display("Test 4: emergency priority for T2 while T1 is green");
        wait (state == S_T1_GREEN);
        pulse_emerg_t2();
        wait (state == S_ALL_RED_TO_T2);
        settle_outputs();
        check(t1_light == RED && t2_light == RED,
              "opposing emergency should first force all-red clearance");
        wait (state == S_EMERG_T2);
        settle_outputs();
        check(t1_light == RED && t2_light == GREEN && !t1_walk && !t2_walk,
              "T2 emergency should receive green with walk signals disabled");
        wait (state == S_T2_YELLOW);
        settle_outputs();
        check(t2_light == YELLOW,
              "T2 emergency phase should exit through yellow");

        $display("Test 5: emergency priority for T1 while T2 is green");
        wait (state == S_T2_GREEN);
        pulse_emerg_t1();
        wait (state == S_ALL_RED_TO_T1);
        settle_outputs();
        check(t1_light == RED && t2_light == RED,
              "T1 emergency should use all-red clearance when T2 was active");
        wait (state == S_EMERG_T1);
        settle_outputs();
        check(t1_light == GREEN && t2_light == RED && !t1_walk && !t2_walk,
              "T1 emergency should receive green with walk signals disabled");

        repeat (8) @(posedge clk);

        if (errors == 0)
            $display("All traffic controller tests passed.");
        else
            $display("%0d traffic controller test(s) failed.", errors);

        $finish;
    end

endmodule
