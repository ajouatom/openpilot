/** Keep the same control when switching languages or comparing a profile. */
export function fitsSettingSegments(lists: readonly (readonly string[] | undefined)[]) {
  return lists.every(list => !list || (list.length <= 3
    && list.every(label => label.trim().length <= 14)
    && list.reduce((sum, label) => sum + label.trim().length, 0) <= 28));
}
