{
  slug = "luba2-awd-lidar";
  displayName = "Mammotion LUBA 2 AWD LiDAR (1500 / 3000 / 5000 / 10000, LB2PLX5)";
  soc = "horizon-x5";
  bspId = "LB2PLX5Bsp";
  middlewareId = "LB2PLX5MidWare";
  internalCodes = [
    "LB2PLX5"
    "LUBA2"
    "HM442"
  ];
  productKeys = [
    "uY54W5rM8YH"
    "a1Ce85210Be"
    "a1BBOJnnjb9"
  ];
  chassisMcu = "STM32H562";
  kernelVersion = "6.1.83";
  bootFormat = "fit-lz4";
  rootDevice = "/dev/root";
  maxBootBytes = 134217728;
  maxSystemBytes = 536870912;
  maxHbreBytes = 268435456;
  maxAppBytes = 2147483648;
  mcuDataUart = "/dev/ttyS2";
  mcuLogUart = "/dev/ttyS3";
  mcuBaud = 1152000;
  eth0Address = "169.199.1.10/24";
  ptp4lEnabled = true;
  lidarStack = [
    "mid360"
    "ak1"
    "rex96"
  ];
}
