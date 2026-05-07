// ==========================================================
// MODULE: baud_gen
// Purpose:
//   Creates a slower timing pulse ("tick") from the fast FPGA
//   system clock. This tick is used by the UART transmitter
//   and receiver so they know when to move to the next bit.
//
// Example:
//   If clk = 100 MHz and BAUD = 115200,
//   this module creates a pulse at the UART bit rate.
// ==========================================================
module baud_gen #(
    parameter integer CLK_FREQ = 100_000_000,
    parameter integer BAUD     = 115200
)(
    input  wire clk,   // main FPGA clock
    input  wire rst,   // reset
    output reg  tick   // one-cycle pulse at UART baud timing
);

    // Number of FPGA clock cycles per UART bit period
    localparam integer DIV = CLK_FREQ / BAUD;

    // Counter used to divide the clock down
    reg [31:0] count;

    always @(posedge clk) begin
        if (rst) begin
            // On reset, clear the counter and tick
            count <= 0;
            tick  <= 1'b0;
        end else begin
            if (count == DIV - 1) begin
                // When the counter reaches the divide value,
                // reset it and generate a one-clock tick pulse
                count <= 0;
                tick  <= 1'b1;
            end else begin
                // Otherwise keep counting and keep tick low
                count <= count + 1;
                tick  <= 1'b0;
            end
        end
    end

endmodule


// ==========================================================
// MODULE: uart_tx
// Purpose:
//   Sends one UART byte out over the TX line.
//
// How it works:
//   - When 'send' is pulsed, it loads:
//       start bit + 8 data bits + stop bit
//     into a shift register
//   - On each baud_tick, it outputs the next bit
//   - busy = 1 while a transmission is in progress
//
// UART format used here:
//   idle = 1
//   start bit = 0
//   8 data bits, LSB first
//   stop bit = 1
// ==========================================================
module uart_tx (
    input  wire       clk,        // FPGA clock
    input  wire       rst,        // reset
    input  wire       baud_tick,  // timing pulse from baud_gen
    input  wire [7:0] data_in,    // byte to send
    input  wire       send,       // pulse high for one clock to start transmission
    output reg        tx,         // UART transmit line
    output reg        busy        // high while byte is being transmitted
);

    // Holds the full UART frame:
    // {stop bit, 8 data bits, start bit}
    reg [9:0] shift_reg;

    // Counts how many bits have been sent so far
    reg [3:0] bit_index;

    always @(posedge clk) begin
        if (rst) begin
            // On reset:
            // - TX idles high
            // - transmitter is not busy
            // - initialize shift register and bit counter
            tx        <= 1'b1;
            busy      <= 1'b0;
            shift_reg <= 10'h3FF;
            bit_index <= 4'd0;
        end else begin
            if (!busy) begin
                // If not currently sending, keep TX high (idle)
                tx <= 1'b1;

                if (send) begin
                    // Load UART frame into shift register
                    // Format: {stop, data_in, start}
                    shift_reg <= {1'b1, data_in, 1'b0};
                    bit_index <= 4'd0;
                    busy      <= 1'b1;
                end
            end else if (baud_tick) begin
                // While busy, output one bit each baud tick
                tx        <= shift_reg[0];
                shift_reg <= {1'b1, shift_reg[9:1]};
                bit_index <= bit_index + 1'b1;

                // After sending all 10 bits, go back to idle
                if (bit_index == 4'd9)
                    busy <= 1'b0;
            end
        end
    end

endmodule


// ==========================================================
// MODULE: uart_rx
// Purpose:
//   Receives one UART byte from the RX line.
//
// How it works:
//   - Watches for a falling edge on RX to detect a start bit
//   - Then samples bits on each baud_tick
//   - Reconstructs the received byte in rx_shift
//   - Pulses data_valid when a full byte has been received
//
// Note:
//   This is a simple UART receiver and assumes the timing is
//   close enough to sample correctly.
// ==========================================================
module uart_rx (
    input  wire       clk,        // FPGA clock
    input  wire       rst,        // reset
    input  wire       baud_tick,  // timing pulse from baud_gen
    input  wire       rx,         // UART receive line
    output reg  [7:0] data_out,   // received byte
    output reg        data_valid  // pulses high when a byte is ready
);

    // Double-register the RX input to reduce metastability risk
    reg rx_d1, rx_d2;

    // Indicates whether the receiver is currently receiving a frame
    reg receiving;

    // Tracks bit position within the UART frame
    reg [3:0] bit_index;

    // Temporary register to build the received byte
    reg [7:0] rx_shift;

    always @(posedge clk) begin
        if (rst) begin
            // Reset everything to idle state
            rx_d1      <= 1'b1;
            rx_d2      <= 1'b1;
            receiving  <= 1'b0;
            bit_index  <= 4'd0;
            rx_shift   <= 8'd0;
            data_out   <= 8'd0;
            data_valid <= 1'b0;
        end else begin
            // Always update the synchronized RX samples
            rx_d1 <= rx;
            rx_d2 <= rx_d1;

            // Default: data_valid is only high for one clock when byte completes
            data_valid <= 1'b0;

            if (!receiving) begin
                // Detect start bit by looking for 1 -> 0 transition
                if (rx_d2 == 1'b1 && rx_d1 == 1'b0) begin
                    receiving <= 1'b1;
                    bit_index <= 4'd0;
                end
            end else if (baud_tick) begin
                // Advance to the next bit position each baud tick
                bit_index <= bit_index + 1'b1;

                case (bit_index)
                    4'd0: begin
                        // Start bit time; ignore actual value here
                    end

                    // Sample the 8 data bits, LSB first
                    4'd1: rx_shift[0] <= rx_d2;
                    4'd2: rx_shift[1] <= rx_d2;
                    4'd3: rx_shift[2] <= rx_d2;
                    4'd4: rx_shift[3] <= rx_d2;
                    4'd5: rx_shift[4] <= rx_d2;
                    4'd6: rx_shift[5] <= rx_d2;
                    4'd7: rx_shift[6] <= rx_d2;
                    4'd8: rx_shift[7] <= rx_d2;

                    4'd9: begin
                        // Stop bit time:
                        // move completed byte to output,
                        // pulse data_valid, and go back idle
                        data_out   <= rx_shift;
                        data_valid <= 1'b1;
                        receiving  <= 1'b0;
                    end
                endcase
            end
        end
    end

endmodule


// ==========================================================
// MODULE: edge_pulse
// Purpose:
//   Converts a rising edge on sig_in into a one-clock pulse.
//
// Example:
//   If sig_in goes 0 -> 1 and stays high,
//   pulse_out will only be high for 1 clock cycle.
// ==========================================================
module edge_pulse (
    input  wire clk,       // FPGA clock
    input  wire rst,       // reset
    input  wire sig_in,    // input signal
    output wire pulse_out  // one-clock pulse on rising edge
);

    // Stores the previous value of sig_in
    reg sig_d;

    always @(posedge clk) begin
        if (rst)
            sig_d <= 1'b0;
        else
            sig_d <= sig_in;
    end

    // pulse_out goes high only when sig_in is high now
    // and was low on the previous clock
    assign pulse_out = sig_in & ~sig_d;

endmodule


// ==========================================================
// MODULE: top_pc_audio_uart
// Purpose:
//   Main top-level module for the DDR audio trigger system.
//
// What it does:
//   - Reads PMOD inputs coming from teammate's board
//   - Interprets:
//       pmoda[1:0] = song select
//       pmoda[2]   = play level
//       pmoda[3]   = stop level
//       pmoda[4]   = beep pulse
//   - Converts those events into UART commands:
//       "1", "2", "3", "S", "B"
//   - Sends commands to the PC over UART
//   - Receives "E" back from Python when song ends
//   - Shows internal state on LEDs for debugging
// ==========================================================
module top_pc_audio_uart (
    input  wire        clk,       // main FPGA clock
    input  wire [15:0] sw,        // board switches
    input  wire [9:0]  pmoda,     // PMOD inputs from teammate's board

    input  wire        UART_rxd,  // UART data from PC to FPGA
    output wire        UART_txd,  // UART data from FPGA to PC

    output wire [15:0] led        // debug LEDs
);

    // Use switch 15 as reset
    wire rst = sw[15];

    // ==================================================
    // Synchronize PMOD inputs into this clock domain
    //
    // Because PMOD signals come from another board, they
    // are asynchronous relative to this FPGA's clock.
    // Two-stage synchronization helps make them safer to use.
    // ==================================================
    reg [9:0] pmoda_d1, pmoda_d2;

    always @(posedge clk) begin
        if (rst) begin
            pmoda_d1 <= 10'd0;
            pmoda_d2 <= 10'd0;
        end else begin
            pmoda_d1 <= pmoda;
            pmoda_d2 <= pmoda_d1;
        end
    end

    // Stable synchronized versions of the important PMOD inputs
    wire [1:0] song_select = pmoda_d2[1:0]; // 00=song1, 01=song2, 10=song3
    wire play_level        = pmoda_d2[2];   // high when play state is active
    wire stop_level        = pmoda_d2[3];   // high when stop state is active
    wire beep_level        = pmoda_d2[4];   // pulse input for beep

    // ==================================================
    // Rising-edge detection for synchronized inputs
    //
    // play and stop are level-based signals from teammate,
    // so we only want to react once when they turn on.
    // beep is also treated as a rising-edge trigger.
    // ==================================================
    reg play_level_d, stop_level_d, beep_level_d;

    always @(posedge clk) begin
        if (rst) begin
            play_level_d <= 1'b0;
            stop_level_d <= 1'b0;
            beep_level_d <= 1'b0;
        end else begin
            play_level_d <= play_level;
            stop_level_d <= stop_level;
            beep_level_d <= beep_level;
        end
    end

    // One-clock pulses when each signal rises from 0 to 1
    wire play_rise = play_level & ~play_level_d;
    wire stop_rise = stop_level & ~stop_level_d;
    wire beep_rise = beep_level & ~beep_level_d;

    // ==================================================
    // UART baud timing generator
    // ==================================================
    wire baud_tick;

    baud_gen #(
        .CLK_FREQ(100_000_000),
        .BAUD(115200)
    ) baud_inst (
        .clk(clk),
        .rst(rst),
        .tick(baud_tick)
    );

    // ==================================================
    // UART transmitter interface signals
    // ==================================================
    reg  [7:0] tx_data;  // byte to send
    reg        tx_send;  // one-clock pulse to start send
    wire       tx_busy;  // high while UART is busy sending

    uart_tx tx_inst (
        .clk(clk),
        .rst(rst),
        .baud_tick(baud_tick),
        .data_in(tx_data),
        .send(tx_send),
        .tx(UART_txd),
        .busy(tx_busy)
    );

    // ==================================================
    // Pending request flags
    //
    // These store play/stop/beep requests until UART is
    // free to send them. This prevents short events from
    // being lost while UART is busy.
    // ==================================================
    reg play_pending;
    reg stop_pending;
    reg beep_pending;

    // Stores the selected song at the moment play starts
    reg [1:0] latched_song_select;

    always @(posedge clk) begin
        if (rst) begin
            play_pending        <= 1'b0;
            stop_pending        <= 1'b0;
            beep_pending        <= 1'b0;
            latched_song_select <= 2'b00;
        end else begin
            // When play turns on, remember the song selection
            // and request a play command if selection is valid
            if (play_rise) begin
                latched_song_select <= song_select;
                if (song_select != 2'b11)
                    play_pending <= 1'b1;
            end

            // When stop turns on, request a stop command
            if (stop_rise) begin
                stop_pending <= 1'b1;
            end

            // When beep pulses high, request a beep command
            if (beep_rise) begin
                beep_pending <= 1'b1;
            end

            // Clear pending flags after their UART command
            // has actually been launched
            if (tx_send && tx_data == "S")
                stop_pending <= 1'b0;

            if (tx_send && (tx_data == "1" || tx_data == "2" || tx_data == "3"))
                play_pending <= 1'b0;

            if (tx_send && tx_data == "B")
                beep_pending <= 1'b0;
        end
    end

    // ==================================================
    // UART command selection logic
    //
    // Sends only when UART is idle.
    // Priority order:
    //   1. stop
    //   2. beep
    //   3. play
    // ==================================================
    always @(posedge clk) begin
        if (rst) begin
            tx_data <= 8'h00;
            tx_send <= 1'b0;
        end else begin
            // Default: do not send unless a condition below sets it
            tx_send <= 1'b0;

            if (!tx_busy) begin
                // Highest priority: stop command
                if (stop_pending) begin
                    tx_data <= "S";
                    tx_send <= 1'b1;

                // Next priority: beep command
                end else if (beep_pending) begin
                    tx_data <= "B";
                    tx_send <= 1'b1;

                // Lowest priority: play command
                end else if (play_pending) begin
                    case (latched_song_select)
                        2'b00: begin
                            tx_data <= "1";
                            tx_send <= 1'b1;
                        end
                        2'b01: begin
                            tx_data <= "2";
                            tx_send <= 1'b1;
                        end
                        2'b10: begin
                            tx_data <= "3";
                            tx_send <= 1'b1;
                        end
                        default: begin
                            // Do nothing for invalid selection 11
                            tx_data <= 8'h00;
                            tx_send <= 1'b0;
                        end
                    endcase
                end
            end
        end
    end

    // ==================================================
    // UART receiver
    //
    // Receives messages back from the PC.
    // Python sends "E" when the song finishes.
    // ==================================================
    wire [7:0] rx_data;
    wire       rx_valid;

    uart_rx rx_inst (
        .clk(clk),
        .rst(rst),
        .baud_tick(baud_tick),
        .rx(UART_rxd),
        .data_out(rx_data),
        .data_valid(rx_valid)
    );

    // ==================================================
    // Song-ended flag
    //
    // Turns on when the FPGA receives "E" from Python.
    // Can be cleared manually with sw[1].
    // ==================================================
    reg song_end_flag;

    always @(posedge clk) begin
        if (rst) begin
            song_end_flag <= 1'b0;
        end else begin
            if (rx_valid && rx_data == "E")
                song_end_flag <= 1'b1;

            if (sw[1])
                song_end_flag <= 1'b0;
        end
    end

    // ==================================================
    // Debug LEDs
    //
    // These let you see what the system is doing:
    // led[1:0]  = current song select
    // led[2]    = play level
    // led[3]    = stop level
    // led[4]    = beep level
    // led[5]    = play pending
    // led[6]    = stop pending
    // led[7]    = beep pending
    // led[8]    = UART busy
    // led[9]    = UART send pulse
    // led[10]   = received song ended signal from PC
    // ==================================================
    assign led[1:0]   = song_select;
    assign led[2]     = play_level;
    assign led[3]     = stop_level;
    assign led[4]     = beep_level;
    assign led[5]     = play_pending;
    assign led[6]     = stop_pending;
    assign led[7]     = beep_pending;
    assign led[8]     = tx_busy;
    assign led[9]     = tx_send;
    assign led[10]    = song_end_flag;
    assign led[15:11] = 5'd0;

endmodule