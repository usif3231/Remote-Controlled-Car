library ieee;
use ieee.std_logic_1164.all;
use work.car_pkg.all;

-- Structured FSM & Priority Controller for the Controlled Remote Car.
-- Enforces strict operating priority (Project I, Tasks 1, 5-11, 14):
--   1. System OFF         : All movement, lights, and sound disabled.
--   2. Obstacle Detection : Movement in the blocked direction is immediately stopped;
--                           other safe directions remain permitted; warning LED + beep activate.
--                           Police Mode NEVER overrides obstacle safety.
--   3. Police/Emergency   : Alternating Red/Blue LEDs + police siren sound active while driving safely.
--   4. Normal Movement    : Executes valid user commands directly.
entity car_controller_fsm is
    port (
        clk           : in  std_logic;
        rst_n         : in  std_logic;
        sys_on        : in  std_logic;
        police_en     : in  std_logic;
        req_cmd       : in  cmd_t;
        obs_front     : in  std_logic; -- '1' = obstacle detected in front
        obs_back      : in  std_logic; -- '1' = obstacle detected in back
        obs_left      : in  std_logic; -- '1' = obstacle detected on left
        obs_right     : in  std_logic; -- '1' = obstacle detected on right
        state_out     : out sys_state_t;
        safe_cmd      : out cmd_t;
        obs_blocked   : out std_logic;
        police_active : out std_logic
    );
end entity car_controller_fsm;

architecture rtl of car_controller_fsm is
    signal current_state : sys_state_t := ST_OFF;
    signal next_state    : sys_state_t := ST_OFF;
    signal dir_blocked   : std_logic   := '0';
begin

    -- Check whether the user's intended direction is blocked by an obstacle
    -- Only restricts the unsafe direction; safe directions remain allowed (Task 7)
    process(req_cmd, obs_front, obs_back, obs_left, obs_right)
    begin
        dir_blocked <= '0';
        case req_cmd is
            when CMD_FORWARD  => dir_blocked <= obs_front;
            when CMD_BACKWARD => dir_blocked <= obs_back;
            when CMD_LEFT     => dir_blocked <= obs_left;
            when CMD_RIGHT    => dir_blocked <= obs_right;
            when CMD_STOP     => dir_blocked <= '0';
        end case;
    end process;

    -- Next-state priority logic
    process(sys_on, dir_blocked, police_en)
    begin
        if sys_on = '0' then
            next_state <= ST_OFF;
        elsif dir_blocked = '1' then
            next_state <= ST_OBS_BLOCKED;
        elsif police_en = '1' then
            next_state <= ST_POLICE_DRIVE;
        else
            next_state <= ST_NORMAL;
        end if;
    end process;

    -- State register (synchronous update)
    process(clk)
    begin
        if rising_edge(clk) then
            if rst_n = '0' then
                current_state <= ST_OFF;
            else
                current_state <= next_state;
            end if;
        end if;
    end process;

    -- Output logic (registered safety guard via current_state + immediate combinational block)
    process(current_state, req_cmd, dir_blocked, sys_on, police_en)
    begin
        -- Safe defaults
        safe_cmd      <= CMD_STOP;
        obs_blocked   <= '0';
        police_active <= '0';

        case current_state is
            when ST_OFF =>
                safe_cmd      <= CMD_STOP;
                obs_blocked   <= '0';
                police_active <= '0';

            when ST_OBS_BLOCKED =>
                -- Movement stays stopped; obstacle warning active (gated by sys_on for zero-cycle OFF safety).
                -- Keep police_active asserted if Police Mode is enabled so lights still indicate Police Mode,
                -- while warning_generator gives buzzer & yellow LED priority to obstacle warning.
                safe_cmd      <= CMD_STOP;
                obs_blocked   <= sys_on;
                police_active <= police_en and sys_on;

            when ST_POLICE_DRIVE =>
                -- Guard against 1-cycle hazard when obstacle appears or system turns off
                if sys_on = '1' and dir_blocked = '0' then
                    safe_cmd <= req_cmd;
                else
                    safe_cmd <= CMD_STOP;
                end if;
                obs_blocked   <= dir_blocked and sys_on;
                police_active <= sys_on;

            when ST_NORMAL =>
                if sys_on = '1' and dir_blocked = '0' then
                    safe_cmd <= req_cmd;
                else
                    safe_cmd <= CMD_STOP;
                end if;
                obs_blocked   <= dir_blocked and sys_on;
                police_active <= '0';
        end case;
    end process;

    state_out <= current_state;

end architecture rtl;
