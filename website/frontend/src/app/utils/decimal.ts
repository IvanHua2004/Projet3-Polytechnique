// A decimal comma, as French writes numbers.
export function frenchDecimal(value: number, digits: number): string {
  return value.toFixed(digits).replace('.', ',');
}
