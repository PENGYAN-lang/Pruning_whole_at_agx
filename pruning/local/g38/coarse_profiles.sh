# Request-local coarse settings. Never change the resident model or fine defaults.
pruning_parse_coarse_profile() {
  local arg selected="" requested
  PRUNING_PROFILE_ARGS=()
  for arg in "$@"; do
    case "$arg" in
      --coarse-fast|--coarse-original)
        requested=original
        [[ "$arg" == --coarse-fast ]] && requested=fast
        if [[ -n "$selected" && "$selected" != "$requested" ]]; then
          echo 'Choose only one of --coarse-fast and --coarse-original.' >&2
          return 2
        fi
        selected="$requested"
        ;;
      *) PRUNING_PROFILE_ARGS+=("$arg") ;;
    esac
  done
  export PRUNING_COARSE_PROFILE="${selected:-${PRUNING_COARSE_PROFILE:-original}}"
  case "$PRUNING_COARSE_PROFILE" in
    original|fast) ;;
    *) echo "Unknown coarse profile: $PRUNING_COARSE_PROFILE" >&2; return 2 ;;
  esac
}

pruning_coarse_profile_args() {
  case "${PRUNING_COARSE_PROFILE:-original}" in
    original)
      PRUNING_COARSE_ARGS=(
        --coarse-view-batch-size 1
        --inference-batch-size "${PRUNING_COARSE_INFERENCE_BATCH_SIZE:-2}"
        --max-predictions 12 --min-relative-score 0.001
        --min-candidate-score 0.0 --region-relative-threshold 0.075
        --rescue-joint-confidence-threshold 0.25 --pixel-color-jump-threshold 0.05)
      ;;
    fast)
      # Batch 2 for tiled coarse inference; batch 8 only for its fine crops.
      PRUNING_COARSE_ARGS=(
        --coarse-view-batch-size 2
        --inference-batch-size "${PRUNING_COARSE_INFERENCE_BATCH_SIZE:-8}"
        --max-predictions 8 --min-relative-score 0.05
        --min-candidate-score 0.0 --region-relative-threshold 0.075
        --rescue-joint-confidence-threshold 0.20 --pixel-color-jump-threshold 0.15)
      ;;
  esac
}
