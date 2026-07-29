# 离线真值标注规范

正式排名不能使用 `data/dataset` 的当前 40 帧开发样本；它们只用于冒烟和参数排错。
冻结测试集使用 `targets.jsonl`，每行一个物理桃袋目标。

```json
{
  "frame_id": "1052",
  "target_id": "tree01-bag03-view01",
  "group_id": "tree01-bag03",
  "split": "test",
  "class_id": 0,
  "bbox": [100, 120, 220, 380],
  "segmentation": [[100,120, 220,120, 220,380, 100,380]],
  "bottom_px": [160.0, 370.0],
  "neck_px": [160.0, 130.0],
  "expected_status": "REOBSERVE",
  "occlusion": "partial",
  "depth_quality": "weak",
  "notes": "袋颈深度孔洞"
}
```

必填字段：`frame_id`、`target_id`、`class_id`、`bbox`、`expected_status`。
推荐字段：`group_id`、`split`、`segmentation`、`bottom_px`、`neck_px`、遮挡和深度质量。

状态规则：

- `ACCEPT`：类别正确、边界可辨、袋底/袋颈有足够实测深度，且可见包络满足工具净空。
- `REOBSERVE`：目标存在，但遮挡、截断、深度孔洞或轴线不确定，应换帧/换视角。
- `REJECT`：非桃袋、明显超工具尺寸、检测框错误或本帧不可用于套入。

同一物理桃袋的所有视角必须使用相同 `group_id`，且只能进入一个数据划分。至少两人
独立标注；状态冲突由第三人复核。最终测试集冻结后不得用于调参。

```bash
venv/bin/python -m peach_pose.e2e_validate \
  --annotations data/annotations/targets.jsonl \
  --output artifacts/e2e_validation.json
```
