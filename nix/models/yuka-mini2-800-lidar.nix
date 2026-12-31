{
  slug = "yuka-mini2-800-lidar";
  displayName = "Mammotion YUKA mini 2 (800 / 1000 LiDAR)";
  soc = "horizon-x5";
  boardId = "boardid-0x0202";
  fdtNode = "fdt5";
  fdtDescription = "FDT-EVB-LP4-1_B";
  configDescription = "X5-EVB-LP4-1_B";
  dtsFile = ../../firmware/extracted/kernel/x5-yuka-mini2-0x0202.dts;
  stockKernelConfig = ../../firmware/extracted/kernel/stock-6.1.83.config;
  rootDevice = "/dev/mmcblk0p12";
  maxBootBytes = 134217728;
  maxSystemBytes = 536870912;
}
