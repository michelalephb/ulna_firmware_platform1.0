CLK_MHZ = 160
DT_REGISTER_MAX = 511
PRESCALERS = (8, 4, 2, 1, 1 / 2, 1 / 4, 1 / 8, 1 / 16)


def calculate_max_dt_ns(clk_mhz: int, prescaler: float) -> float:
    steps_per_ns = clk_mhz / 1000 * prescaler
    return DT_REGISTER_MAX / steps_per_ns


def calculate_step_ns(clk_mhz: int, prescaler: float) -> float:
    steps_per_ns = clk_mhz / 1000 * prescaler
    return 1 / steps_per_ns


def main() -> None:
    print(f"// {'clk':<3}  {'prescaler':<9}  {'dt max (ns)':<11}  {'min step (ns)':<13}")
    for prescaler in PRESCALERS:
        max_dt_ns = calculate_max_dt_ns(CLK_MHZ, prescaler)
        step_ns = calculate_step_ns(CLK_MHZ, prescaler)
        print(
            f"// {CLK_MHZ:<3}  {prescaler:<9g}  "
            f"{max_dt_ns:<11.2f}  {step_ns:<13.4f}"
        )


if __name__ == "__main__":
    main()
