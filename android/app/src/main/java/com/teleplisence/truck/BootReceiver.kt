package com.teleplisence.truck

import android.content.BroadcastReceiver
import android.content.Context
import android.content.Intent
import android.provider.Settings
import android.util.Log

/**
 * Phone switched on: open the truck app, which starts the link as usual. (Android 15 won't start
 * a camera foreground service from the boot broadcast, and the face screen needs the activity
 * anyway.) Opening an activity from the background needs "Display over other apps".
 */
class BootReceiver : BroadcastReceiver() {
    override fun onReceive(ctx: Context, intent: Intent) {
        if (intent.action != Intent.ACTION_BOOT_COMPLETED && intent.action != "android.intent.action.QUICKBOOT_POWERON") return
        if (!Settings.canDrawOverlays(ctx)) { Log.w("BootReceiver", "can't open the app at boot: 'Display over other apps' not allowed"); return }
        Log.i("BootReceiver", "boot: opening the truck app")
        ctx.startActivity(Intent(ctx, MainActivity::class.java).addFlags(Intent.FLAG_ACTIVITY_NEW_TASK))
    }
}
