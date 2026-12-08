package me.shind0.carrotweb;

import android.content.ContentProvider;
import android.content.ContentValues;
import android.database.Cursor;
import android.database.MatrixCursor;
import android.net.Uri;
import android.os.ParcelFileDescriptor;
import android.provider.OpenableColumns;
import java.io.File;
import java.io.FileNotFoundException;

/** Temporary camera grants expose only randomly named captures, never app storage. */
public final class CaptureProvider extends ContentProvider {
  public boolean onCreate() { return true; }
  static File file(android.content.Context context, Uri uri) throws FileNotFoundException {
    if (!"content".equals(uri.getScheme()) || !"me.shind0.carrotweb.captures".equals(uri.getAuthority())
        || uri.getQuery() != null || uri.getFragment() != null || uri.getPath() == null
        || !uri.getPath().matches("/qr-[a-f0-9-]{36}\\.jpg")) throw new FileNotFoundException();
    return new File(new File(context.getCacheDir(), "captures"), uri.getLastPathSegment());
  }
  public ParcelFileDescriptor openFile(Uri uri, String mode) throws FileNotFoundException {
    int flags;
    if ("r".equals(mode)) flags = ParcelFileDescriptor.MODE_READ_ONLY;
    else if ("w".equals(mode) || "wt".equals(mode)) flags = ParcelFileDescriptor.MODE_WRITE_ONLY | ParcelFileDescriptor.MODE_TRUNCATE;
    else if ("rw".equals(mode)) flags = ParcelFileDescriptor.MODE_READ_WRITE;
    else throw new FileNotFoundException("Unsupported mode");
    File target = file(getContext(), uri);
    if (!target.isFile()) throw new FileNotFoundException();
    return ParcelFileDescriptor.open(target, flags);
  }
  public String getType(Uri uri) { return "image/jpeg"; }
  public Cursor query(Uri uri, String[] projection, String selection, String[] args, String sort) {
    MatrixCursor result = new MatrixCursor(new String[]{OpenableColumns.DISPLAY_NAME, OpenableColumns.SIZE});
    try { File f = file(getContext(), uri); result.addRow(new Object[]{f.getName(), f.length()}); } catch (FileNotFoundException ignored) {}
    return result;
  }
  public Uri insert(Uri u, ContentValues v) { throw new UnsupportedOperationException(); }
  public int update(Uri u, ContentValues v, String s, String[] a) { throw new UnsupportedOperationException(); }
  public int delete(Uri u, String s, String[] a) { throw new UnsupportedOperationException(); }
}
