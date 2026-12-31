{
  slug = "luba-mini2-awd-lidar";
  displayName = "Mammotion LUBA mini / mini 2 AWD (800 / 1000 / 1500 / 2000 LiDAR)";
  soc = "horizon-x5";
  middlewareId = "LMNX5AMidWare";
  internalCodes = [
    "HM432"
    "HM434"
    "LMNX5A"
  ];
  productKeys = [
    "CDYuKXTYrSP"
    "a1YbcqQYFv2"
    "FpstPz2SpwH"
    "a1jDMfG2Fgj"
    "a1vtZq9LUFS"
  ];
  chassisMcu = "STM32H5";
  rootDevice = "/dev/root";
  maxBootBytes = 134217728;
  maxSystemBytes = 536870912;
  mcuDataUart = "/dev/ttyS2";
  mcuLogUart = "/dev/ttyS3";
  mcuBaud = 1152000;
}
