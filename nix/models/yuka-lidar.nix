{
  slug = "yuka-lidar";
  displayName = "Mammotion YUKA (600 / 1000 / 1500 / 2000 LiDAR)";
  soc = "horizon-x5";
  middlewareId = "MN101X5Midware";
  internalCodes = [
    "MN232"
    "MN101"
    "MN100"
  ];
  productKeys = [
    "rBGTwYhfhyY"
    "NnbeYtaEUGE"
  ];
  chassisMcu = "STM32H5";
  rootDevice = "/dev/root";
  maxBootBytes = 134217728;
  maxSystemBytes = 536870912;
  mcuDataUart = "/dev/ttyS2";
  mcuLogUart = "/dev/ttyS3";
  mcuBaud = 1152000;
}
