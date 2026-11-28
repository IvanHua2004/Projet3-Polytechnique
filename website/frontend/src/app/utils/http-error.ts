import { HttpErrorResponse } from '@angular/common/http';
import { BACKEND_UNREACHABLE_MESSAGE } from '@app/constants/const/mission.const';

export function formatHttpError(
  error: HttpErrorResponse,
  prefix?: string,
  fallback: string = BACKEND_UNREACHABLE_MESSAGE,
): string {
  const reason = (error.error as { message?: string } | null)?.message;
  if (!reason) {
    return fallback;
  }
  return prefix ? `${prefix} : ${reason}` : reason;
}
