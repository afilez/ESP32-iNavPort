/*
 * Link-guard probe entry point.
 *
 * The probe is built by spec/run_link_guard.cmake from the logic-condition
 * source set with every receiver implementation removed.  Linking must fail
 * with undefined `rxGetChannelValue' and must not fail on mspLegacyConfig,
 * which proves the engine binds the receiver symbol instead of a local weak
 * fallback.  This function never runs.
 */
int main(void)
{
    return 0;
}
