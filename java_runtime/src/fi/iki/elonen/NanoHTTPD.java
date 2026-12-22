package fi.iki.elonen;

import java.util.HashMap;
import java.util.Map;

/** Only enough of the robot's web server library for team code to compile. It serves nothing in the simulator. */
public abstract class NanoHTTPD {
    public static final String MIME_PLAINTEXT = "text/plain", MIME_HTML = "text/html";

    public interface IHTTPSession {
        Map<String, String> getParms();
        Map<String, String> getHeaders();
        String getUri();
    }

    public static class Response {
        public interface IStatus {
            String getDescription();
            int getRequestStatus();
        }
        public enum Status implements IStatus {
            OK(200, "OK"), BAD_REQUEST(400, "Bad Request"), NOT_FOUND(404, "Not Found"),
            INTERNAL_ERROR(500, "Internal Server Error");
            private final int code;
            private final String text;
            Status(int code, String text) { this.code = code; this.text = text; }
            public String getDescription() { return code + " " + text; }
            public int getRequestStatus() { return code; }
        }
        private final IStatus status;
        private final String mimeType, text;
        private final Map<String, String> headers = new HashMap<>();
        Response(IStatus status, String mimeType, String text) {
            this.status = status; this.mimeType = mimeType; this.text = text;
        }
        public IStatus getStatus() { return status; }
        public String getMimeType() { return mimeType; }
        public String getText() { return text; }
        public void addHeader(String name, String value) { headers.put(name, value); }
        public String getHeader(String name) { return headers.get(name); }
    }

    public static final class ResponseException extends Exception {
        private final Response.Status status;
        public ResponseException(Response.Status status, String message) { super(message); this.status = status; }
        public Response.Status getStatus() { return status; }
    }

    public static Response newFixedLengthResponse(Response.IStatus status, String mimeType, String text) {
        return new Response(status, mimeType, text);
    }
    public static Response newFixedLengthResponse(String text) {
        return newFixedLengthResponse(Response.Status.OK, MIME_HTML, text);
    }
}
