class SerialTransmitter {
    public:

        // ===================== General Utility ==========================

        void packData(String label, auto value, timestamp=0, unit="")
        // for simple scaclar data

        void packVector3(String label, Eigen::Vector3f value, timestamp=0, unit="")
        // for 3D vector data
        

        void packQuaternion(String label, Eigen::Quaternionf value, timestamp=0, unit="")
        // for quaternion data

        void sendPacket(timestamp)
        // send the packed data as a json packet, plus timestamp.
        // Use tag begin / end to distinguish the packet from oter serial texts.
        /*
        e.g.
        <begin_data_packet>
        json......
        <end_data_packet>

        */
        // clear packet holdder after sending.

        // ============== Sender for IMU data =======================

        void sendIMUData(const IMUDriver::SampleData sample, const Estimator::Estimate estimate, timestamp)
        // Send to matlab for plotting
        // To plot (essentially) IMU raw data: Gyroscope, Accelerometer
        // Wand orientation, 
        // g-compensated linear acceleration, Home-frame acceleration,
        // Estimated linear velocity


}