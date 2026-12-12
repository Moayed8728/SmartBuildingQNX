/* Process 3 executable: telemetry, GenAI host bridge, fault-injection harness */
int telemetry_main(int argc, char **argv);
int main(int argc, char **argv) { return telemetry_main(argc, argv); }
