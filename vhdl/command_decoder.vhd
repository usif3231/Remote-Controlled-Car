library ieee;
use ieee.std_logic_1164.all;
use work.car_pkg.all;

-- Decodes user movement commands from either:
--   remote_sel = '0' : DE10-Lite switches SW[4:0] (S, R, L, B, F)
--                      Enforces strict conflict handling:
--                        * SW[4] (Stop) overrides all directions -> CMD_STOP
--                        * Simultaneous conflicting directions (e.g. F+B) -> CMD_STOP + conflict_flag='1'
--                        * No direction pressed -> CMD_STOP
--   remote_sel = '1' : ESP32-CAM 3-bit code {GPIO_16, GPIO_15, GPIO_14} = {IO14, IO13, IO12}
--                      Includes a digital stability/glitch filter (1 ms) so multi-pin transition
--                      skew on IO12..IO14 (e.g., 001 -> 101 -> 100) can NEVER cause false movement
--                      or accidentally toggle Police Mode.
--                        "000" -> CMD_STOP (safe boot default, IO12=0)
--                        "001" -> CMD_FORWARD
--                        "010" -> CMD_BACKWARD
--                        "011" -> CMD_LEFT
--                        "100" -> CMD_RIGHT
--                        "101" -> Toggle remote Police Mode (rising edge after stability filter)
--                        "110","111" -> Reserved / safe CMD_STOP
entity command_decoder is
    generic (
        CLK_FREQ_HZ : positive := 50_000_000
    );
    port (
        clk               : in  std_logic;
        rst_n             : in  std_logic;
        sys_on            : in  std_logic;
        remote_sel        : in  std_logic;
        sw_cmd            : in  std_logic_vector(4 downto 0); -- (4)=S, (3)=R, (2)=L, (1)=B, (0)=F
        remote_code       : in  std_logic_vector(2 downto 0); -- (2)=IO14, (1)=IO13, (0)=IO12
        cmd_out           : out cmd_t;
        conflict_detected : out std_logic;
        remote_police_en  : out std_logic
    );
end entity command_decoder;

architecture rtl of command_decoder is
    -- 1 ms stability window for ESP32-CAM 3-bit parallel GPIO lines
    constant STABLE_TICKS : positive := CLK_FREQ_HZ / 1000;

    signal last_raw_code    : std_logic_vector(2 downto 0) := "000";
    signal stable_code      : std_logic_vector(2 downto 0) := "000";
    signal stable_cnt       : integer range 0 to STABLE_TICKS - 1 := 0;

    signal prev_police_code : std_logic := '0';
    signal police_toggle_r  : std_logic := '0';
begin

    -- Stability / glitch filter for 3-bit ESP32 remote input
    -- Rejects transient multi-bit skew glitches shorter than 1 ms
    process(clk)
    begin
        if rising_edge(clk) then
            if rst_n = '0' or sys_on = '0' or remote_sel = '0' then
                last_raw_code <= "000";
                stable_code   <= "000";
                stable_cnt    <= 0;
            else
                if remote_code = last_raw_code then
                    if stable_cnt = STABLE_TICKS - 1 then
                        stable_code <= remote_code;
                    else
                        stable_cnt <= stable_cnt + 1;
                    end if;
                else
                    last_raw_code <= remote_code;
                    stable_cnt    <= 0;
                end if;
            end if;
        end if;
    end process;

    -- Combinational command decoding with strict conflict safety
    process(remote_sel, sw_cmd, stable_code)
        variable dir_bits : std_logic_vector(3 downto 0);
    begin
        cmd_out           <= CMD_STOP;
        conflict_detected <= '0';

        if remote_sel = '0' then
            -- Manual DE10-Lite switch mode
            dir_bits := sw_cmd(3 downto 0); -- R, L, B, F

            if sw_cmd(4) = '1' then
                -- Dedicated Stop command takes highest priority among movement inputs
                cmd_out <= CMD_STOP;
            else
                case dir_bits is
                    when "0000" => cmd_out <= CMD_STOP;
                    when "0001" => cmd_out <= CMD_FORWARD;
                    when "0010" => cmd_out <= CMD_BACKWARD;
                    when "0100" => cmd_out <= CMD_LEFT;
                    when "1000" => cmd_out <= CMD_RIGHT;
                    when others =>
                        -- Any simultaneous / conflicting inputs stop the vehicle safely
                        cmd_out           <= CMD_STOP;
                        conflict_detected <= '1';
                end case;
            end if;
        else
            -- ESP32-CAM 3-bit glitch-filtered remote mode
            case stable_code is
                when "001"  => cmd_out <= CMD_FORWARD;
                when "010"  => cmd_out <= CMD_BACKWARD;
                when "011"  => cmd_out <= CMD_LEFT;
                when "100"  => cmd_out <= CMD_RIGHT;
                when others => cmd_out <= CMD_STOP; -- "000", "101", "110", "111"
            end case;
        end if;
    end process;

    -- Latch Police Mode toggle pulse ("101") from ESP32-CAM;
    -- clears cleanly on reset, system OFF, or when switching back to DE10-Lite switches (remote_sel='0')
    process(clk)
        variable is_police_code : std_logic;
    begin
        if rising_edge(clk) then
            if rst_n = '0' or sys_on = '0' or remote_sel = '0' then
                prev_police_code <= '0';
                police_toggle_r  <= '0';
            else
                if stable_code = "101" then
                    is_police_code := '1';
                else
                    is_police_code := '0';
                end if;

                if is_police_code = '1' and prev_police_code = '0' then
                    police_toggle_r <= not police_toggle_r;
                end if;

                prev_police_code <= is_police_code;
            end if;
        end if;
    end process;

    remote_police_en <= police_toggle_r and remote_sel;

end architecture rtl;
